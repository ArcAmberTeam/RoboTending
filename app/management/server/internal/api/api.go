// Package api owns the management API and serializes station changes.
package api

import (
	"context"
	"crypto/subtle"
	"encoding/json"
	"io"
	"net/http"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"robotending/management/internal/bridge"
	"robotending/management/internal/handlingconfig"
)

type Station interface {
	Run(context.Context, string) (bridge.Reply, error)
	Control(context.Context, []byte) (bridge.Reply, error)
}

type HandlingSettingsStore interface {
	Load(context.Context) (handlingconfig.Settings, error)
	Save(context.Context, float64) (handlingconfig.Settings, error)
}

type server struct {
	settings      HandlingSettingsStore
	station       Station
	token         string
	busy          atomic.Bool
	handlingEpoch atomic.Uint64
}

type component struct {
	ID        string `json:"id"`
	Available bool   `json:"available"`
	Output    string `json:"output"`
}

func New(station Station, token string, settings HandlingSettingsStore) http.Handler {
	s := &server{station: station, token: token, settings: settings}
	mux := http.NewServeMux()
	mux.HandleFunc("GET /v1/status", s.status)
	mux.HandleFunc("POST /v1/actions/{action}", s.action)
	mux.HandleFunc("POST /v1/operator", s.operator)
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		supplied := strings.TrimPrefix(r.Header.Get("Authorization"), "Bearer ")
		if token == "" || subtle.ConstantTimeCompare([]byte(supplied), []byte(s.token)) != 1 {
			respond(w, http.StatusUnauthorized, map[string]string{"error": "Unauthorized"})
			return
		}
		w.Header().Set("Cache-Control", "no-store")
		mux.ServeHTTP(w, r)
	})
}

func (s *server) operator(w http.ResponseWriter, r *http.Request) {
	input, err := io.ReadAll(http.MaxBytesReader(w, r.Body, 4096))
	var request struct {
		SpeedDegS     *float64 `json:"speedDegS"`
		Draft         string   `json:"draft"`
		XMM           *float64 `json:"xMm"`
		YMM           *float64 `json:"yMm"`
		HorizontalFov *float64 `json:"horizontalFovDeg"`
		Location      string   `json:"location"`
		TagID         *int     `json:"tagId"`
		Family        string   `json:"family"`
		Size          *float64 `json:"size"`
		Resolution    string   `json:"resolution"`
		IncludeImage  *bool    `json:"includeImage"`
		Action        string   `json:"action"`
		Interface     string   `json:"interface"`
		Camera        string   `json:"camera"`
		Enabled       *bool    `json:"enabled"`
	}
	if err != nil || json.Unmarshal(input, &request) != nil {
		respond(w, http.StatusBadRequest, map[string]string{"error": "Invalid operator request"})
		return
	}
	switch request.Action {
	case "pickup_test", "collect", "feed", "cycle_stop", "cycle_state", "cycle_reset", "handling_settings", "handling_settings_save":
	case "state", "can_list", "can_select", "camera_list", "camera_select", "camera_resolutions", "camera_resolution", "camera_frame", "vision_state", "vision_connect", "yolo_enable", "camera_view_set", "calibration_state", "calibration_begin", "calibration_preview", "calibration_save", "connect", "enable", "disable", "hold", "return_zero", "snapshot", "rviz_mode", "tag", "approach", "arm102", "zero", "undo", "target", "speed", "open_rviz", "detach":
	default:
		respond(w, http.StatusBadRequest, map[string]string{"error": "Unsupported operator action"})
		return
	}
	if request.Action == "handling_settings_save" {
		if request.SpeedDegS == nil {
			respond(w, http.StatusBadRequest, map[string]string{"error": "请输入机械臂速度"})
			return
		}
		if _, err := handlingconfig.Values(*request.SpeedDegS); err != nil {
			respond(w, http.StatusBadRequest, map[string]string{"error": err.Error()})
			return
		}
	}
	if request.Action == "can_select" && (len(request.Interface) == 0 || len(request.Interface) > 512 || strings.ContainsAny(request.Interface, "\x00\r\n")) {
		respond(w, http.StatusBadRequest, map[string]string{"error": "Invalid CAN interface"})
		return
	}
	if (request.Action == "camera_select" || request.Action == "camera_resolution" || request.Action == "camera_view_set" || request.Action == "calibration_preview") && (len(request.Camera) == 0 || len(request.Camera) > 512 || strings.ContainsAny(request.Camera, "\x00\r\n")) {
		respond(w, http.StatusBadRequest, map[string]string{"error": "Invalid camera"})
		return
	}
	if (request.Action == "camera_resolution" || request.Action == "camera_view_set" || request.Action == "calibration_preview") && request.Resolution != "480p" && request.Resolution != "720p" && request.Resolution != "1080p" {
		respond(w, http.StatusBadRequest, map[string]string{"error": "Invalid camera resolution"})
		return
	}
	if request.Action == "yolo_enable" && request.Enabled == nil {
		respond(w, http.StatusBadRequest, map[string]string{"error": "enabled must be boolean"})
		return
	}
	if request.Action == "camera_view_set" && (request.HorizontalFov == nil || *request.HorizontalFov < 10 || *request.HorizontalFov > 170) {
		respond(w, http.StatusBadRequest, map[string]string{"error": "View angle must be 10–170 degrees"})
		return
	}
	if request.Action == "calibration_begin" && request.Location != "fixture" && request.Location != "output_tray" && request.Location != "input_tray" {
		respond(w, http.StatusBadRequest, map[string]string{"error": "Invalid calibration location"})
		return
	}
	if request.Action == "calibration_preview" && ((request.Location != "fixture" && request.Location != "output_tray" && request.Location != "input_tray") || request.TagID == nil || *request.TagID < 0 || *request.TagID > 65535 || len(request.Family) == 0 || len(request.Family) > 32 || request.Size == nil || *request.Size < 10 || *request.Size > 300) {
		respond(w, http.StatusBadRequest, map[string]string{"error": "Invalid AprilTag calibration request"})
		return
	}
	if request.Action == "calibration_save" && ((request.Location != "fixture" && request.Location != "output_tray" && request.Location != "input_tray") || len(request.Draft) != 36 || request.XMM == nil || request.YMM == nil || *request.XMM < -500 || *request.XMM > 500 || *request.YMM < -500 || *request.YMM > 500) {
		respond(w, http.StatusBadRequest, map[string]string{"error": "Invalid calibration point"})
		return
	}
	if request.Action != "handling_settings" && request.Action != "cycle_stop" && request.Action != "cycle_state" && request.Action != "state" && request.Action != "can_list" && request.Action != "camera_list" && request.Action != "camera_resolutions" && request.Action != "camera_frame" && request.Action != "vision_state" && request.Action != "calibration_state" && request.Action != "hold" && request.Action != "detach" {
		if !s.busy.CompareAndSwap(false, true) {
			respond(w, http.StatusConflict, map[string]string{"error": "A station operation is already running"})
			return
		}
		defer s.busy.Store(false)
	}
	timeout := 6 * time.Second
	if request.Action == "enable" || request.Action == "connect" || request.Action == "vision_connect" || request.Action == "pickup_test" || request.Action == "collect" || request.Action == "feed" {
		timeout = 90 * time.Second
	} else if request.Action == "disable" {
		timeout = 20 * time.Second
	}
	ctx, cancel := context.WithTimeout(r.Context(), timeout)
	defer cancel()
	if request.Action == "cycle_stop" || request.Action == "hold" || request.Action == "detach" {
		s.handlingEpoch.Add(1)
	}
	if request.Action == "handling_settings" || request.Action == "handling_settings_save" {
		if s.settings == nil {
			respond(w, http.StatusServiceUnavailable, map[string]string{"error": "本地 MySQL 速度服务不可用"})
			return
		}
		var value handlingconfig.Settings
		if request.Action == "handling_settings_save" {
			value, err = s.settings.Save(ctx, *request.SpeedDegS)
		} else {
			value, err = s.settings.Load(ctx)
		}
		if err != nil {
			respond(w, http.StatusBadGateway, map[string]string{"error": err.Error()})
		} else {
			respond(w, http.StatusOK, value)
		}
		return
	}
	var reply bridge.Reply
	if request.Action == "pickup_test" || request.Action == "collect" || request.Action == "feed" {
		reply, err = s.startHandling(ctx, request.Action)
	} else if request.Action == "vision_connect" {
		reply, err = s.connectVision(ctx)
	} else if request.Action == "connect" {
		reply, err = s.connect(ctx)
	} else if request.Action == "enable" {
		reply, err = s.enable(ctx)
	} else if request.Action == "disable" {
		reply, err = s.disable(ctx)
	} else {
		reply, err = s.station.Control(ctx, input)
	}
	if err != nil {
		respond(w, http.StatusBadGateway, map[string]string{"error": err.Error()})
	} else if !reply.OK {
		respond(w, http.StatusUnprocessableEntity, map[string]string{"error": reply.Output})
	} else {
		respond(w, http.StatusOK, reply.Data)
	}
}

func respond(w http.ResponseWriter, code int, data any) {
	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(code)
	_ = json.NewEncoder(w).Encode(data)
}

func (s *server) status(w http.ResponseWriter, r *http.Request) {
	components := make([]component, 3)
	var waiting sync.WaitGroup
	for index, name := range []string{"status", "ros", "system"} {
		waiting.Add(1)
		go func(index int, name string) {
			defer waiting.Done()
			ctx, cancel := context.WithTimeout(r.Context(), 12*time.Second)
			defer cancel()
			reply, err := s.station.Run(ctx, name)
			if err != nil {
				reply = bridge.Reply{Output: err.Error()}
			}
			components[index] = component{ID: name, Available: reply.OK, Output: reply.Output}
		}(index, name)
	}
	waiting.Wait()
	respond(w, http.StatusOK, map[string]any{
		"components": components, "busy": s.busy.Load(), "checkedAt": time.Now().UTC(),
	})
}

func (s *server) action(w http.ResponseWriter, r *http.Request) {
	action := r.PathValue("action")
	switch action {
	case "start", "restart", "stop":
	default:
		respond(w, http.StatusBadRequest, map[string]string{"error": "Unsupported action"})
		return
	}
	if !s.busy.CompareAndSwap(false, true) {
		respond(w, http.StatusConflict, map[string]string{"error": "A station operation is already running"})
		return
	}
	defer s.busy.Store(false)
	// An accepted operation completes even if the window closes its HTTP request.
	ctx, cancel := context.WithTimeout(context.WithoutCancel(r.Context()), 90*time.Second)
	defer cancel()
	reply, err := s.station.Run(ctx, action)
	if err != nil {
		respond(w, http.StatusBadGateway, map[string]string{"error": err.Error()})
		return
	}
	if !reply.OK {
		respond(w, http.StatusUnprocessableEntity, map[string]string{"error": reply.Output})
		return
	}
	respond(w, http.StatusOK, reply)
}
