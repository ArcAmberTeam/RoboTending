package api_test

import (
	"context"
	"net/http"
	"net/http/httptest"
	"strings"
	"testing"

	"robotending/management/internal/api"
	"robotending/management/internal/bridge"
)

func connectRequest(handler http.Handler, ctx context.Context) *httptest.ResponseRecorder {
	r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(`{"action":"connect"}`)).WithContext(ctx)
	r.Header.Set("Authorization", "Bearer secret")
	w := httptest.NewRecorder()
	handler.ServeHTTP(w, r)
	return w
}

func TestConnectionWaitsForFreshJointsWithoutPowerCommands(t *testing.T) {
	var calls []string
	states := []string{
		`{"mode":"read_only","feedback":false}`,
		`{"mode":"read_only","feedback":true,"joints":[1,2,3,4,5,6]}`,
	}
	handler := api.New(stationFunc(func(_ context.Context, command string) (bridge.Reply, error) {
		calls = append(calls, command)
		switch command {
		case "observe":
			return bridge.Reply{OK: true}, nil
		case `{"action":"state"}`:
			state := states[0]
			states = states[1:]
			return armReply(state), nil
		default:
			t.Fatalf("automatic connection changed motor state: %s", command)
			return bridge.Reply{}, nil
		}
	}), "secret", nil)
	response := connectRequest(handler, context.Background())
	if response.Code != http.StatusOK || !strings.Contains(response.Body.String(), `"joints":[1,2,3,4,5,6]`) {
		t.Fatalf("joint feedback lost: %d %s", response.Code, response.Body.String())
	}
	if strings.Join(calls, ",") != `observe,{"action":"state"},{"action":"state"}` {
		t.Fatalf("unexpected startup sequence: %v", calls)
	}
}

func TestConnectionPreservesExistingDriverModesAndBusyState(t *testing.T) {
	for _, mode := range []string{"read_only", "disabled", "rviz", "hold", "fault"} {
		t.Run(mode, func(t *testing.T) {
			state := `{"mode":"` + mode + `","feedback":true,"busy":true}`
			handler := api.New(stationFunc(func(_ context.Context, command string) (bridge.Reply, error) {
				if command == "observe" {
					return bridge.Reply{OK: true}, nil
				}
				if command != `{"action":"state"}` {
					t.Fatalf("connection changed existing state: %s", command)
				}
				return armReply(state), nil
			}), "secret", nil)
			response := connectRequest(handler, context.Background())
			if response.Code != http.StatusOK || strings.TrimSpace(response.Body.String()) != state {
				t.Fatalf("driver state not preserved: %s", response.Body.String())
			}
		})
	}
}

func TestConnectionFailureNeverArmsOrReportsStaleDataAsSuccess(t *testing.T) {
	for _, scenario := range []string{"startup failure", "invalid response", "stale feedback"} {
		t.Run(scenario, func(t *testing.T) {
			ctx, cancel := context.WithCancel(context.Background())
			defer cancel()
			handler := api.New(stationFunc(func(_ context.Context, command string) (bridge.Reply, error) {
				if command == "observe" {
					return bridge.Reply{OK: scenario != "startup failure", Output: scenario}, nil
				}
				if command != `{"action":"state"}` || scenario == "startup failure" {
					t.Fatalf("unexpected command after failed startup: %s", command)
				}
				if scenario == "invalid response" {
					return armReply(`{"accepted":true}`), nil
				}
				cancel()
				return armReply(`{"mode":"read_only","feedback":false}`), nil
			}), "secret", nil)
			if response := connectRequest(handler, ctx); response.Code == http.StatusOK {
				t.Fatalf("connection failure accepted: %s", response.Body.String())
			}
		})
	}
}

func TestConnectionSerializesWithEnableAndAllowsStatePolling(t *testing.T) {
	entered, release := make(chan struct{}), make(chan struct{})
	handler := api.New(stationFunc(func(_ context.Context, command string) (bridge.Reply, error) {
		if command == "observe" {
			close(entered)
			<-release
			return bridge.Reply{OK: true}, nil
		}
		if command != `{"action":"state"}` {
			t.Fatalf("power request raced with startup: %s", command)
		}
		return armReply(`{"mode":"read_only","feedback":true}`), nil
	}), "secret", nil)
	done := make(chan *httptest.ResponseRecorder, 1)
	go func() { done <- connectRequest(handler, context.Background()) }()
	<-entered
	blocked := enableRequest(handler, context.Background())
	r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(`{"action":"state"}`))
	r.Header.Set("Authorization", "Bearer secret")
	state := httptest.NewRecorder()
	handler.ServeHTTP(state, r)
	close(release)
	completed := <-done
	if blocked.Code != http.StatusConflict || state.Code != http.StatusOK || completed.Code != http.StatusOK {
		t.Fatalf("connection isolation failed: enable=%d state=%d completed=%d", blocked.Code, state.Code, completed.Code)
	}
}
