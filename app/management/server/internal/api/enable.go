package api

import (
	"context"
	"encoding/json"
	"fmt"
	"time"

	"robotending/management/internal/bridge"
)

type armState struct {
	Mode     *string         `json:"mode"`
	Feedback bool            `json:"feedback"`
	Busy     bool            `json:"busy"`
	Allowed  map[string]bool `json:"allowed"`
	Notice   string          `json:"notice"`
}

type armPhase int

const (
	awaitReady armPhase = iota
	awaitEnabled
	awaitDisabled
	awaitFeedback
)

func (s armState) disabled() bool {
	return s.Mode != nil && s.Feedback && (*s.Mode == "disabled" || *s.Mode == "read_only")
}

func (s armState) enabled() bool {
	if s.Mode == nil || !s.Feedback {
		return false
	}
	switch *s.Mode {
	case "hold", "rviz", "tag", "tag_approach", "arm102":
		return true
	}
	return false
}

// An explicit click prepares the driver, sends enable once, then verifies fresh
// driver feedback. An accepted ROS request alone is never reported as success.
func (s *server) enable(ctx context.Context) (bridge.Reply, error) {
	reply, err := s.station.Run(ctx, "connect")
	if err != nil {
		return bridge.Reply{}, fmt.Errorf("启动机械臂通信失败：%w", err)
	}
	if !reply.OK {
		return bridge.Reply{}, fmt.Errorf("启动机械臂通信失败：%s", reply.Output)
	}
	readyCtx, cancel := context.WithTimeout(ctx, 15*time.Second)
	reply, state, err := s.waitForArm(readyCtx, awaitReady)
	cancel()
	if err != nil || state.enabled() {
		return reply, err
	}
	if err := ctx.Err(); err != nil {
		return bridge.Reply{}, err
	}
	if err := s.requestPower(ctx, "enable"); err != nil {
		return bridge.Reply{}, err
	}
	confirmCtx, cancel := context.WithTimeout(ctx, 8*time.Second)
	defer cancel()
	reply, _, err = s.waitForArm(confirmCtx, awaitEnabled)
	return reply, err
}

func (s *server) disable(ctx context.Context) (bridge.Reply, error) {
	// Switching off must never start or restart station services.
	readCtx, cancel := context.WithTimeout(ctx, 6*time.Second)
	reply, err := s.station.Control(readCtx, []byte(`{"action":"state"}`))
	cancel()
	var state armState
	if err == nil && reply.OK && json.Unmarshal(reply.Data, &state) == nil && state.disabled() && !state.Busy {
		return reply, nil
	}
	if err := ctx.Err(); err != nil {
		return bridge.Reply{}, err
	}
	if err := s.requestPower(ctx, "disable"); err != nil {
		return bridge.Reply{}, err
	}
	confirmCtx, cancel := context.WithTimeout(ctx, 8*time.Second)
	defer cancel()
	reply, _, err = s.waitForArm(confirmCtx, awaitDisabled)
	return reply, err
}

func (s *server) requestPower(ctx context.Context, action string) error {
	label := "使能"
	if action == "disable" {
		label = "失能"
	}
	commandCtx, cancel := context.WithTimeout(ctx, 6*time.Second)
	defer cancel()
	input, _ := json.Marshal(map[string]string{"action": action})
	reply, err := s.station.Control(commandCtx, input)
	if err != nil {
		return fmt.Errorf("未收到%s请求回复，请核对机械臂当前状态：%w", label, err)
	}
	if !reply.OK {
		return fmt.Errorf("%s被拒绝：%s", label, reply.Output)
	}
	var acceptance struct {
		Accepted bool `json:"accepted"`
	}
	if json.Unmarshal(reply.Data, &acceptance) != nil || !acceptance.Accepted {
		return fmt.Errorf("%s请求未被 ROS 网关接受", label)
	}
	return nil
}

func (s *server) waitForArm(ctx context.Context, phase armPhase) (bridge.Reply, armState, error) {
	detail := "等待机械臂连接与新鲜关节反馈"
	for {
		if err := ctx.Err(); err != nil {
			message := "机械臂通信未就绪"
			if phase == awaitEnabled {
				message = "未确认使能结果，请核对机械臂当前状态"
			} else if phase == awaitDisabled {
				message = "未确认失能结果，请核对机械臂当前状态"
			} else if phase == awaitFeedback {
				message = "未收到机械臂关节数据"
			}
			return bridge.Reply{}, armState{}, fmt.Errorf("%s：%s（%w）", message, detail, err)
		}
		readCtx, cancel := context.WithTimeout(ctx, 6*time.Second)
		reply, err := s.station.Control(readCtx, []byte(`{"action":"state"}`))
		cancel()
		if err != nil {
			detail = err.Error()
		} else if !reply.OK {
			detail = reply.Output
		} else {
			var state armState
			if json.Unmarshal(reply.Data, &state) != nil || state.Mode == nil {
				return bridge.Reply{}, state, fmt.Errorf("ROS 网关返回了无效的机械臂状态")
			}
			if phase == awaitFeedback && state.Feedback {
				return reply, state, nil
			}
			if *state.Mode == "fault" && phase != awaitDisabled && phase != awaitFeedback {
				return bridge.Reply{}, state, fmt.Errorf("机械臂处于故障状态：%s", state.Notice)
			}
			if *state.Mode == "unmanaged" && phase != awaitDisabled && phase != awaitFeedback {
				return bridge.Reply{}, state, fmt.Errorf("电机仍使能但驱动未接管，请支撑机械臂后先失能")
			}
			if phase == awaitReady && state.Busy {
				return bridge.Reply{}, state, fmt.Errorf("机械臂正在执行其他操作")
			}
			confirmed := (phase == awaitReady || phase == awaitEnabled) && state.enabled() || phase == awaitDisabled && state.disabled()
			ready := phase == awaitReady && state.Feedback && *state.Mode == "disabled" && state.Allowed["enable"]
			if !state.Busy && (confirmed || ready) {
				return reply, state, nil
			}
			if state.Notice != "" {
				detail = state.Notice
			} else if *state.Mode == "read_only" && phase != awaitFeedback {
				detail = "驱动仍处于只读模式，请检查驱动启动日志"
			}
		}
		timer := time.NewTimer(100 * time.Millisecond)
		select {
		case <-ctx.Done():
			timer.Stop()
		case <-timer.C:
		}
	}
}
