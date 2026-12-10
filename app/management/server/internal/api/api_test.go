package api_test

import (
	"context"
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"strings"
	"sync/atomic"
	"testing"

	"robotending/management/internal/api"
	"robotending/management/internal/bridge"
)

type stationFunc func(context.Context, string) (bridge.Reply, error)

func (f stationFunc) Control(ctx context.Context, input []byte) (bridge.Reply, error) {
	return f(ctx, string(input))
}

func TestOperatorRequestValidationAndStructuredReply(t *testing.T) {
	var calls atomic.Int32
	handler := api.New(stationFunc(func(ctx context.Context, input string) (bridge.Reply, error) {
		calls.Add(1)
		var request map[string]any
		if err := json.Unmarshal([]byte(input), &request); err != nil {
			t.Fatal(err)
		}
		if request["action"] != "target" {
			t.Fatalf("unexpected action: %v", request)
		}
		return bridge.Reply{OK: true, Data: json.RawMessage(`{"accepted":true}`)}, nil
	}), "secret", nil)
	for _, test := range []struct {
		input string
		code  int
	}{
		{`{"action":"shell"}`, http.StatusBadRequest},
		{`{"action":"target","family":"25h9","id":2}`, http.StatusOK},
		{strings.Repeat("x", 4097), http.StatusBadRequest},
	} {
		r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(test.input))
		r.Header.Set("Authorization", "Bearer secret")
		response := httptest.NewRecorder()
		handler.ServeHTTP(response, r)
		if response.Code != test.code {
			t.Fatalf("status %d, want %d: %s", response.Code, test.code, response.Body.String())
		}
		if response.Code == http.StatusOK && !strings.Contains(response.Body.String(), `"accepted":true`) {
			t.Fatal("structured reply lost")
		}
	}
	if calls.Load() != 1 {
		t.Fatal("invalid request reached Rust")
	}
}

func (f stationFunc) Run(ctx context.Context, command string) (bridge.Reply, error) {
	return f(ctx, command)
}

func request(handler http.Handler, method, path, token string) *httptest.ResponseRecorder {
	r := httptest.NewRequest(method, path, nil)
	r.Header.Set("Authorization", "Bearer "+token)
	response := httptest.NewRecorder()
	handler.ServeHTTP(response, r)
	return response
}

func TestAuthorizationValidationAndFailure(t *testing.T) {
	var calls atomic.Int32
	handler := api.New(stationFunc(func(ctx context.Context, command string) (bridge.Reply, error) {
		calls.Add(1)
		return bridge.Reply{OK: false, Output: "station unavailable"}, nil
	}), "secret", nil)
	for _, test := range []struct {
		path, token string
		code        int
	}{
		{"/v1/actions/start", "wrong", http.StatusUnauthorized},
		{"/v1/actions/shell", "secret", http.StatusBadRequest},
		{"/v1/actions/stop", "secret", http.StatusUnprocessableEntity},
	} {
		response := request(handler, "POST", test.path, test.token)
		if response.Code != test.code {
			t.Fatalf("%s: %d, want %d", test.path, response.Code, test.code)
		}
	}
	if calls.Load() != 1 {
		t.Fatalf("unvalidated operations reached station: %d", calls.Load())
	}
	response := request(handler, "GET", "/v1/status", "secret")
	if response.Code != http.StatusOK || !strings.Contains(response.Body.String(), `"available":false`) {
		t.Fatalf("offline components must be reported: %s", response.Body.String())
	}
}

func TestOperationsAreSerializedAndReleaseAfterCompletion(t *testing.T) {
	entered, release := make(chan struct{}, 1), make(chan struct{})
	handler := api.New(stationFunc(func(ctx context.Context, command string) (bridge.Reply, error) {
		entered <- struct{}{}
		<-release
		return bridge.Reply{OK: true}, nil
	}), "secret", nil)
	done := make(chan *httptest.ResponseRecorder, 1)
	go func() { done <- request(handler, "POST", "/v1/actions/start", "secret") }()
	<-entered
	response := request(handler, "POST", "/v1/actions/stop", "secret")
	if response.Code != http.StatusConflict {
		t.Fatalf("concurrent operation accepted: %d", response.Code)
	}
	close(release)
	if (<-done).Code != http.StatusOK {
		t.Fatal("first operation failed")
	}
	response = request(handler, "POST", "/v1/actions/stop", "secret")
	if response.Code != http.StatusOK {
		t.Fatalf("operation lock was not released: %d", response.Code)
	}
}
