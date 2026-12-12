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

func TestCalibrationRequestsValidateAndPreserveCoordinates(t *testing.T) {
	var calls []string
	handler := api.New(stationFunc(func(_ context.Context, input string) (bridge.Reply, error) {
		calls = append(calls, input)
		return bridge.Reply{OK: true, Data: json.RawMessage(`{"configured":true,"locations":{}}`)}, nil
	}), "secret", nil)
	request := func(input string) *httptest.ResponseRecorder {
		r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(input))
		r.Header.Set("Authorization", "Bearer secret")
		w := httptest.NewRecorder()
		handler.ServeHTTP(w, r)
		return w
	}
	for _, input := range []string{
		`{"action":"camera_view_set","camera":"/dev/video2","resolution":"480p","horizontalFovDeg":180}`,
		`{"action":"camera_view_set","camera":"/dev/video2","resolution":"480p"}`,
		`{"action":"calibration_preview","location":"fixture","camera":"/dev/video2","resolution":"480p"}`,
		`{"action":"calibration_begin","location":"invalid"}`,
		`{"action":"calibration_save","location":"fixture","draft":"bad","xMm":20,"yMm":30}`,
		`{"action":"calibration_save","location":"fixture","draft":"00000000-0000-0000-0000-000000000000","xMm":501,"yMm":30}`,
	} {
		if w := request(input); w.Code != http.StatusBadRequest {
			t.Fatalf("accepted %s: %s", input, w.Body.String())
		}
	}
	if len(calls) != 0 {
		t.Fatal("invalid request reached station")
	}
	for _, input := range []string{
		`{"action":"calibration_state"}`,
		`{"action":"calibration_begin","location":"fixture"}`,
		`{"action":"camera_view_set","camera":"/dev/video2","resolution":"480p","horizontalFovDeg":90}`,
		`{"action":"calibration_preview","location":"fixture","camera":"/dev/video2","resolution":"480p","tagId":0,"family":"25h9","size":40}`,
		`{"action":"calibration_save","location":"fixture","draft":"00000000-0000-0000-0000-000000000000","xMm":-50.5,"yMm":300}`,
	} {
		if w := request(input); w.Code != http.StatusOK {
			t.Fatal(w.Body.String())
		}
		if calls[len(calls)-1] != input {
			t.Fatal("calibration request changed")
		}
	}
}
