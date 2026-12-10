package api_test

import (
	"context"
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"strings"
	"testing"

	"robotending/management/internal/api"
	"robotending/management/internal/bridge"
)

func TestCANValidationAndROSInventory(t *testing.T) {
	calls := 0
	handler := api.New(stationFunc(func(_ context.Context, input string) (bridge.Reply, error) {
		calls++
		if input != `{"action":"can_list"}` {
			t.Fatalf("unexpected station request: %s", input)
		}
		return bridge.Reply{OK: true, Data: json.RawMessage(`{"interfaces":[{"id":"socketcan:can0","available":true}],"selected":"socketcan:can0","canSelect":true}`)}, nil
	}), "secret", nil)
	for _, input := range []string{`{"action":"can_select"}`, `{"action":"can_select","interface":1}`, `{"action":"can_select","interface":"x\n"}`, `{"action":"can_select","interface":"` + strings.Repeat("x", 513) + `"}`, `{"action":"can_list"}`} {
		r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(input))
		r.Header.Set("Authorization", "Bearer secret")
		w := httptest.NewRecorder()
		handler.ServeHTTP(w, r)
		want := http.StatusBadRequest
		if input == `{"action":"can_list"}` {
			want = http.StatusOK
			if !strings.Contains(w.Body.String(), `"socketcan:can0"`) {
				t.Fatal("ROS inventory was lost")
			}
		}
		if w.Code != want {
			t.Fatalf("%s: %d %s", input, w.Code, w.Body.String())
		}
	}
	if calls != 1 {
		t.Fatal("invalid selection reached ROS")
	}
}

func TestCANSelectionSerializesWithPowerWhileInventoryRemainsReadable(t *testing.T) {
	started, release, done := make(chan struct{}), make(chan struct{}), make(chan struct{})
	handler := api.New(stationFunc(func(_ context.Context, input string) (bridge.Reply, error) {
		if strings.Contains(input, "can_select") {
			close(started)
			<-release
		} else if input != `{"action":"can_list"}` {
			t.Errorf("unexpected station action: %s", input)
		}
		return bridge.Reply{OK: true, Data: json.RawMessage(`{"accepted":true}`)}, nil
	}), "secret", nil)
	request := func(input string) *httptest.ResponseRecorder {
		r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(input))
		r.Header.Set("Authorization", "Bearer secret")
		w := httptest.NewRecorder()
		handler.ServeHTTP(w, r)
		return w
	}
	go func() {
		defer close(done)
		if w := request(`{"action":"can_select","interface":"socketcan:can0"}`); w.Code != http.StatusOK {
			t.Errorf("selection failed: %s", w.Body.String())
		}
	}()
	<-started
	defer func() { close(release); <-done }()
	for _, action := range []string{"enable", "connect", "disable", "can_select", "camera_select", "camera_resolution", "vision_connect", "yolo_enable"} {
		w := request(`{"action":"` + action + `","interface":"socketcan:can1","camera":"/dev/video0","resolution":"720p","enabled":true}`)
		if w.Code != http.StatusConflict {
			t.Fatalf("concurrent %s was not rejected: %d", action, w.Code)
		}
	}
	if w := request(`{"action":"can_list"}`); w.Code != http.StatusOK {
		t.Fatal("read-only enumeration blocked by selection")
	}
}
