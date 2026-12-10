package api_test

import (
	"context"
	"fmt"
	"net/http"
	"net/http/httptest"
	"strings"
	"testing"

	"robotending/management/internal/api"
	"robotending/management/internal/bridge"
)

func disableRequest(handler http.Handler, ctx context.Context) *httptest.ResponseRecorder {
	r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(`{"action":"disable"}`)).WithContext(ctx)
	r.Header.Set("Authorization", "Bearer secret")
	w := httptest.NewRecorder()
	handler.ServeHTTP(w, r)
	return w
}

func TestDisableWaitsForFreshConfirmationWithoutStartingServices(t *testing.T) {
	var calls []string
	states := []string{
		`{"mode":"unmanaged","feedback":true}`,
		`{"mode":"unmanaged","feedback":true,"busy":false}`,
		`{"mode":"fault","feedback":true,"busy":true}`,
		`{"mode":"disabled","feedback":false}`,
		`{"mode":"disabled","feedback":true,"busy":false}`,
	}
	handler := api.New(stationFunc(func(_ context.Context, command string) (bridge.Reply, error) {
		calls = append(calls, command)
		switch command {
		case `{"action":"state"}`:
			state := states[0]
			states = states[1:]
			return armReply(state), nil
		case `{"action":"disable"}`:
			return armReply(`{"accepted":true}`), nil
		default:
			t.Fatalf("disable must not start or restart services: %s", command)
			return bridge.Reply{}, nil
		}
	}), "secret", nil)
	response := disableRequest(handler, context.Background())
	if response.Code != http.StatusOK || !strings.Contains(response.Body.String(), `"mode":"disabled"`) || len(states) != 0 {
		t.Fatalf("unconfirmed disable: %d %s", response.Code, response.Body.String())
	}
	want := []string{`{"action":"state"}`, `{"action":"disable"}`, `{"action":"state"}`, `{"action":"state"}`, `{"action":"state"}`, `{"action":"state"}`}
	if strings.Join(calls, ",") != strings.Join(want, ",") {
		t.Fatalf("unexpected disable sequence: %v", calls)
	}
}

func TestDisableFailureIsNotRetriedOrReportedAsSuccess(t *testing.T) {
	for _, scenario := range []string{"rejected", "not accepted", "socket unavailable", "feedback lost", "still enabled", "cancel after acceptance"} {
		t.Run(scenario, func(t *testing.T) {
			ctx, cancel := context.WithCancel(context.Background())
			defer cancel()
			disableCalls := 0
			handler := api.New(stationFunc(func(_ context.Context, command string) (bridge.Reply, error) {
				switch command {
				case `{"action":"disable"}`:
					disableCalls++
					switch scenario {
					case "rejected":
						return bridge.Reply{Output: "driver unavailable"}, nil
					case "not accepted":
						return armReply(`{"accepted":false}`), nil
					case "socket unavailable":
						return bridge.Reply{}, fmt.Errorf("socket unavailable")
					case "cancel after acceptance":
						cancel()
					}
					return armReply(`{"accepted":true}`), nil
				case `{"action":"state"}`:
					if scenario == "socket unavailable" {
						return bridge.Reply{}, fmt.Errorf("socket unavailable")
					}
					if disableCalls > 0 {
						cancel()
						if scenario == "feedback lost" {
							return armReply(`{"mode":"disabled","feedback":false}`), nil
						}
					}
					return armReply(`{"mode":"rviz","feedback":true}`), nil
				default:
					t.Fatalf("disable must not start or restart services: %s", command)
					return bridge.Reply{}, nil
				}
			}), "secret", nil)
			response := disableRequest(handler, ctx)
			if response.Code == http.StatusOK || disableCalls != 1 {
				t.Fatalf("unsafe retry or false success: calls=%d response=%s", disableCalls, response.Body.String())
			}
		})
	}
}

func TestAlreadyDisabledDoesNotSendAnotherMotorCommand(t *testing.T) {
	for _, state := range []string{`{"mode":"disabled","feedback":true}`, `{"mode":"read_only","feedback":true}`} {
		handler := api.New(stationFunc(func(_ context.Context, command string) (bridge.Reply, error) {
			if command != `{"action":"state"}` {
				t.Fatalf("unexpected motor command: %s", command)
			}
			return armReply(state), nil
		}), "secret", nil)
		if response := disableRequest(handler, context.Background()); response.Code != http.StatusOK {
			t.Fatalf("already disabled state lost: %s", response.Body.String())
		}
	}
}
