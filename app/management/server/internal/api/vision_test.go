package api_test

import (
	"context"
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"robotending/management/internal/api"
	"robotending/management/internal/bridge"
	"strings"
	"testing"
)

func TestCameraValidationAndIndependentVisionStartup(t *testing.T) {
	var calls []string
	handler := api.New(stationFunc(func(_ context.Context, input string) (bridge.Reply, error) {
		calls = append(calls, input)
		return bridge.Reply{OK: true, Data: json.RawMessage(`{"cameras":[],"selected":"/dev/video0"}`)}, nil
	}), "secret", nil)
	for _, input := range []string{`{"action":"camera_resolution","camera":"/dev/video0","resolution":"4k"}`, `{"action":"camera_resolution","resolution":"720p"}`, `{"action":"state","includeImage":1}`, `{"action":"camera_select"}`, `{"action":"camera_select","camera":"x\n"}`, `{"action":"yolo_enable","enabled":1}`, `{"action":"yolo_enable"}`} {
		r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(input))
		r.Header.Set("Authorization", "Bearer secret")
		w := httptest.NewRecorder()
		handler.ServeHTTP(w, r)
		if w.Code != http.StatusBadRequest {
			t.Fatalf("%s: %d", input, w.Code)
		}
	}
	if len(calls) != 0 {
		t.Fatal("invalid camera request reached ROS")
	}
	r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(`{"action":"vision_connect"}`))
	r.Header.Set("Authorization", "Bearer secret")
	w := httptest.NewRecorder()
	handler.ServeHTTP(w, r)
	if w.Code != http.StatusOK {
		t.Fatal(w.Body.String())
	}
	if len(calls) != 2 || calls[0] != "vision" || calls[1] != `{"action":"camera_list"}` {
		t.Fatalf("vision startup touched unexpected services: %v", calls)
	}
}
