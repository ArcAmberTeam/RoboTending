package api_test

import (
	"context"
	"encoding/json"
	"net/http/httptest"
	"strings"
	"sync"
	"testing"

	"robotending/management/internal/api"
	"robotending/management/internal/bridge"
)

type handlingStation struct {
	mu                sync.Mutex
	commands          []string
	canceled          bool
	launch, release   chan struct{}
	prepare, prepared chan struct{}
}

func (s *handlingStation) Run(_ context.Context, command string) (bridge.Reply, error) {
	s.mu.Lock()
	s.commands = append(s.commands, command)
	s.mu.Unlock()
	close(s.launch)
	<-s.release
	return bridge.Reply{OK: true}, nil
}

func (s *handlingStation) Control(_ context.Context, input []byte) (bridge.Reply, error) {
	var request map[string]string
	_ = json.Unmarshal(input, &request)
	if request["action"] == "cycle_prepare" && s.prepare != nil {
		close(s.prepare)
		<-s.prepared
	}
	s.mu.Lock()
	defer s.mu.Unlock()
	s.commands = append(s.commands, request["action"])
	switch request["action"] {
	case "cycle_prepare":
		return bridge.Reply{OK: true, Data: json.RawMessage(`{"runId":"00000000-0000-0000-0000-000000000001"}`)}, nil
	case "cycle_stop":
		s.canceled = true
		return bridge.Reply{OK: true, Data: json.RawMessage(`{"active":false}`)}, nil
	case "cycle_begin":
		return bridge.Reply{OK: !s.canceled, Output: "canceled", Data: json.RawMessage(`{"active":true}`)}, nil
	default:
		return bridge.Reply{Output: "unexpected command"}, nil
	}
}

func TestHandlingStopBypassesLauncherLockAndInvalidatesLateStart(t *testing.T) {
	station := &handlingStation{launch: make(chan struct{}), release: make(chan struct{})}
	handler := api.New(station, "secret", nil)
	request := func(action string) *httptest.ResponseRecorder {
		r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(`{"action":"`+action+`"}`))
		r.Header.Set("Authorization", "Bearer secret")
		w := httptest.NewRecorder()
		handler.ServeHTTP(w, r)
		return w
	}
	done := make(chan *httptest.ResponseRecorder, 1)
	go func() { done <- request("pickup_test") }()
	<-station.launch
	if w := request("cycle_stop"); w.Code != 200 {
		t.Fatal(w.Body.String())
	}
	close(station.release)
	if w := <-done; w.Code != 502 {
		t.Fatalf("late start accepted: %d %s", w.Code, w.Body.String())
	}
	station.mu.Lock()
	defer station.mu.Unlock()
	for _, command := range station.commands {
		if command == "enable" || command == "connect" {
			t.Fatal("task startup enabled hardware")
		}
	}
	if station.commands[0] != "cycle_prepare" || station.commands[1] != "handling" {
		t.Fatalf("unexpected startup order: %v", station.commands)
	}
}

func TestStopBeforeROSReservationReplyNeverLaunchesPlanner(t *testing.T) {
	station := &handlingStation{prepare: make(chan struct{}), prepared: make(chan struct{})}
	handler := api.New(station, "secret", nil)
	request := func(action string) *httptest.ResponseRecorder {
		r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(`{"action":"`+action+`"}`))
		r.Header.Set("Authorization", "Bearer secret")
		w := httptest.NewRecorder()
		handler.ServeHTTP(w, r)
		return w
	}
	done := make(chan *httptest.ResponseRecorder, 1)
	go func() { done <- request("pickup_test") }()
	<-station.prepare
	if w := request("cycle_stop"); w.Code != 200 {
		t.Fatal(w.Body.String())
	}
	close(station.prepared)
	if w := <-done; w.Code != 502 {
		t.Fatal("canceled preparation continued")
	}
	station.mu.Lock()
	defer station.mu.Unlock()
	for _, command := range station.commands {
		if command == "handling" || command == "cycle_begin" {
			t.Fatal("late reservation started motion")
		}
	}
}

func TestHandlingInternalBeginIsNotExposedToBrowser(t *testing.T) {
	handler := api.New(&handlingStation{}, "secret", nil)
	r := httptest.NewRequest("POST", "/v1/operator", strings.NewReader(`{"action":"cycle_begin","runId":"fake"}`))
	r.Header.Set("Authorization", "Bearer secret")
	w := httptest.NewRecorder()
	handler.ServeHTTP(w, r)
	if w.Code != 400 {
		t.Fatal(w.Code)
	}
}
