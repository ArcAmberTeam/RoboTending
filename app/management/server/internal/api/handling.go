package api

import (
	"context"
	"encoding/json"
	"fmt"
	"time"

	"robotending/management/internal/bridge"
)

// Reserve before launching MoveIt; a late response cannot restart a canceled
// run. Preparing this service never enables motors or sends a trajectory.
func (s *server) startHandling(ctx context.Context, kind string) (bridge.Reply, error) {
	epoch := s.handlingEpoch.Load()
	request, _ := json.Marshal(map[string]string{"action": "cycle_prepare", "kind": kind})
	reply, err := s.station.Control(ctx, request)
	if err != nil || !reply.OK {
		return reply, err
	}
	var reservation struct {
		RunID string `json:"runId"`
	}
	if json.Unmarshal(reply.Data, &reservation) != nil || len(reservation.RunID) != 36 {
		return bridge.Reply{}, fmt.Errorf("ROS 未返回有效的取放任务编号")
	}
	started := false
	defer func() {
		if started {
			return
		}
		cleanup, cancel := context.WithTimeout(context.WithoutCancel(ctx), 4*time.Second)
		defer cancel()
		input, _ := json.Marshal(map[string]string{"action": "cycle_stop", "runId": reservation.RunID})
		_, _ = s.station.Control(cleanup, input)
	}()
	if epoch != s.handlingEpoch.Load() {
		return bridge.Reply{}, fmt.Errorf("取放准备已取消")
	}
	reply, err = s.station.Run(ctx, "handling")
	if err != nil {
		return reply, fmt.Errorf("启动取放规划服务失败：%w", err)
	}
	if !reply.OK {
		return reply, nil
	}
	if err = ctx.Err(); err != nil {
		return bridge.Reply{}, err
	}
	if epoch != s.handlingEpoch.Load() {
		return bridge.Reply{}, fmt.Errorf("取放准备已取消")
	}
	request, _ = json.Marshal(map[string]string{"action": "cycle_begin", "runId": reservation.RunID})
	reply, err = s.station.Control(ctx, request)
	started = err == nil && reply.OK
	return reply, err
}
