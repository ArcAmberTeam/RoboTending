package api_test

import (
	"context"
	"errors"
	"net/http"
	"net/http/httptest"
	"strings"
	"testing"

	"robotending/management/internal/api"
	"robotending/management/internal/bridge"
	"robotending/management/internal/handlingconfig"
)

type memorySettings struct {
	speed   float64
	writes  int
	failure error
}

func (m *memorySettings) Load(context.Context) (handlingconfig.Settings, error) {
	if m.failure != nil {
		return handlingconfig.Settings{}, m.failure
	}
	return handlingconfig.Values(m.speed)
}
func (m *memorySettings) Save(_ context.Context, speed float64) (handlingconfig.Settings, error) {
	if m.failure != nil {
		return handlingconfig.Settings{}, m.failure
	}
	m.speed = speed
	m.writes++
	return m.Load(context.Background())
}
func settingsRequest(handler http.Handler, input string) *httptest.ResponseRecorder {
	r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(input))
	r.Header.Set("Authorization", "Bearer secret")
	out := httptest.NewRecorder()
	handler.ServeHTTP(out, r)
	return out
}
func TestHandlingSpeedPersistsWithoutSendingStationCommands(t *testing.T) {
	store := &memorySettings{speed: 4}
	station := stationFunc(func(context.Context, string) (bridge.Reply, error) {
		t.Fatal("Settings must not enable or move the arm")
		return bridge.Reply{}, nil
	})
	handler := api.New(station, "secret", store)
	for _, input := range []string{`{"action":"handling_settings_save"}`, `{"action":"handling_settings_save","speedDegS":null}`, `{"action":"handling_settings_save","speedDegS":true}`, `{"action":"handling_settings_save","speedDegS":0}`, `{"action":"handling_settings_save","speedDegS":10.1}`} {
		if out := settingsRequest(handler, input); out.Code != http.StatusBadRequest {
			t.Fatalf("invalid speed accepted: %s", out.Body)
		}
	}
	if store.writes != 0 {
		t.Fatal("Invalid input changed settings")
	}
	out := settingsRequest(handler, `{"action":"handling_settings"}`)
	if out.Code != 200 || !strings.Contains(out.Body.String(), `"speedDegS":4`) {
		t.Fatal(out.Body)
	}
	out = settingsRequest(handler, `{"action":"handling_settings_save","speedDegS":6.5}`)
	if out.Code != 200 || store.speed != 6.5 || store.writes != 1 {
		t.Fatal(out.Body)
	}
	// A fresh HTTP handler reloads the persisted setting, with no renderer cache.
	out = settingsRequest(api.New(station, "secret", store), `{"action":"handling_settings"}`)
	if !strings.Contains(out.Body.String(), `"speedDegS":6.5`) {
		t.Fatal(out.Body)
	}
	store.failure = errors.New("database unavailable")
	out = settingsRequest(handler, `{"action":"handling_settings_save","speedDegS":5}`)
	if out.Code != 502 || store.speed != 6.5 {
		t.Fatal("Failed save was reported as committed")
	}
}
