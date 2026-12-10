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

func armReply(data string) bridge.Reply {
	return bridge.Reply{OK: true, Data: json.RawMessage(data)}
}

func enableRequest(handler http.Handler, ctx context.Context) *httptest.ResponseRecorder {
	r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(`{"action":"enable"}`)).WithContext(ctx)
	r.Header.Set("Authorization", "Bearer secret")
	w := httptest.NewRecorder()
	handler.ServeHTTP(w, r)
	return w
}

func TestEnableWaitsForFeedbackAndDriverConfirmation(t *testing.T) {
	var calls []string
	states := []string{
		`{"mode":"disabled","feedback":false,"allowed":{"enable":true}}`,
		`{"mode":"disabled","feedback":true,"allowed":{"enable":true}}`,
		`{"mode":"disabled","feedback":true,"busy":true}`,
		`{"mode":"rviz","feedback":true,"busy":false}`,
	}
	handler := api.New(stationFunc(func(ctx context.Context, command string) (bridge.Reply, error) {
		calls = append(calls, command)
		switch command {
		case "connect":
			return bridge.Reply{OK: true}, nil
		case `{"action":"state"}`:
			state := states[0]
			states = states[1:]
			return armReply(state), nil
		case `{"action":"enable"}`:
			return armReply(`{"accepted":true}`), nil
		default:
			t.Fatalf("unexpected operation %s", command)
			return bridge.Reply{}, nil
		}
	}), "secret", nil)
	response := enableRequest(handler, context.Background())
	if response.Code != http.StatusOK || !strings.Contains(response.Body.String(), `"mode":"rviz"`) {
		t.Fatalf("unconfirmed enable: %d %s", response.Code, response.Body.String())
	}
	want := []string{"connect", `{"action":"state"}`, `{"action":"state"}`, `{"action":"enable"}`, `{"action":"state"}`, `{"action":"state"}`}
	if strings.Join(calls, ",") != strings.Join(want, ",") {
		t.Fatalf("unsafe enable sequence: %v", calls)
	}
}

func TestEnableDoesNotArmWhenPreparationOrReadinessFails(t *testing.T) {
	for _, state := range []string{"startup failure", `{"mode":"fault","notice":"motor fault"}`,
		`{"mode":"unmanaged","feedback":true}`,
		`{"mode":"disabled","feedback":true,"busy":true}`, `{"accepted":true}`} {
		t.Run(state, func(t *testing.T) {
			handler := api.New(stationFunc(func(ctx context.Context, command string) (bridge.Reply, error) {
				if command == "connect" {
					return bridge.Reply{OK: state != "startup failure", Output: state}, nil
				}
				if command != `{"action":"state"}` {
					t.Fatalf("enable sent to unavailable driver: %s", command)
				}
				return armReply(state), nil
			}), "secret", nil)
			if response := enableRequest(handler, context.Background()); response.Code == http.StatusOK {
				t.Fatalf("unavailable driver accepted: %s", response.Body.String())
			}
		})
	}
}

func TestEnableFailureIsNotRetriedOrReportedAsSuccess(t *testing.T) {
	for _, scenario := range []string{"rejected", "not accepted", "fault after acceptance", "cancel after acceptance", "feedback lost"} {
		t.Run(scenario, func(t *testing.T) {
			ctx, cancel := context.WithCancel(context.Background())
			defer cancel()
			enableCalls := 0
			handler := api.New(stationFunc(func(_ context.Context, command string) (bridge.Reply, error) {
				switch command {
				case "connect":
					return bridge.Reply{OK: true}, nil
				case `{"action":"enable"}`:
					enableCalls++
					if scenario == "rejected" {
						return bridge.Reply{Output: "disabled motors required"}, nil
					}
					if scenario == "not accepted" {
						return armReply(`{"accepted":false}`), nil
					}
					if scenario == "cancel after acceptance" {
						cancel()
					}
					return armReply(`{"accepted":true}`), nil
				default:
					if enableCalls == 0 {
						return armReply(`{"mode":"disabled","feedback":true,"allowed":{"enable":true}}`), nil
					}
					if scenario == "feedback lost" {
						cancel()
						return armReply(`{"mode":"rviz","feedback":false}`), nil
					}
					return armReply(`{"mode":"fault","notice":"motor refused enable"}`), nil
				}
			}), "secret", nil)
			response := enableRequest(handler, ctx)
			if response.Code == http.StatusOK || enableCalls != 1 {
				t.Fatalf("unsafe retry or false success: calls=%d response=%s", enableCalls, response.Body.String())
			}
		})
	}
}

func TestEnableAlreadyEnabledDoesNotSendAnotherMotorCommand(t *testing.T) {
	handler := api.New(stationFunc(func(ctx context.Context, command string) (bridge.Reply, error) {
		if command == "connect" {
			return bridge.Reply{OK: true}, nil
		}
		if command != `{"action":"state"}` {
			t.Fatalf("repeated motor enable: %s", command)
		}
		return armReply(`{"mode":"hold","feedback":true}`), nil
	}), "secret", nil)
	if response := enableRequest(handler, context.Background()); response.Code != http.StatusOK {
		t.Fatalf("already enabled state lost: %s", response.Body.String())
	}
}

func TestEnableNeverUsesStaleFeedback(t *testing.T) {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	handler := api.New(stationFunc(func(_ context.Context, command string) (bridge.Reply, error) {
		if command == "connect" {
			return bridge.Reply{OK: true}, nil
		}
		if command != `{"action":"state"}` {
			t.Fatalf("armed without fresh feedback: %s", command)
		}
		cancel()
		return armReply(`{"mode":"disabled","feedback":false,"allowed":{"enable":true}}`), nil
	}), "secret", nil)
	if response := enableRequest(handler, ctx); response.Code == http.StatusOK {
		t.Fatal("stale feedback accepted")
	}
}

func TestEnableSerializesOperationsButAllowsStateReads(t *testing.T) {
	entered, release := make(chan struct{}), make(chan struct{})
	handler := api.New(stationFunc(func(ctx context.Context, command string) (bridge.Reply, error) {
		if command == "connect" {
			close(entered)
			<-release
			return bridge.Reply{OK: true}, nil
		}
		return armReply(`{"mode":"hold","feedback":true}`), nil
	}), "secret", nil)
	done := make(chan *httptest.ResponseRecorder, 1)
	go func() { done <- enableRequest(handler, context.Background()) }()
	<-entered
	repeated := enableRequest(handler, context.Background())
	stop := request(handler, "POST", "/v1/actions/stop", "secret")
	r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(`{"action":"state"}`))
	r.Header.Set("Authorization", "Bearer secret")
	state := httptest.NewRecorder()
	handler.ServeHTTP(state, r)
	close(release)
	completed := <-done
	if repeated.Code != http.StatusConflict || stop.Code != http.StatusConflict || state.Code != http.StatusOK || completed.Code != http.StatusOK {
		t.Fatalf("operation isolation failed: enable=%d stop=%d state=%d completed=%d", repeated.Code, stop.Code, state.Code, completed.Code)
	}
}
