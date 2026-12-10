package api

import (
	"context"
	"fmt"
	"time"

	"robotending/management/internal/bridge"
)

// Connection starts telemetry only. Existing drivers and their power/motion
// state are preserved; a new driver starts read-only, without --motion.
func (s *server) connect(ctx context.Context) (bridge.Reply, error) {
	reply, err := s.station.Run(ctx, "observe")
	if err != nil {
		return bridge.Reply{}, fmt.Errorf("连接机械臂失败：%w", err)
	}
	if !reply.OK {
		return bridge.Reply{}, fmt.Errorf("连接机械臂失败：%s", reply.Output)
	}
	feedbackCtx, cancel := context.WithTimeout(ctx, 15*time.Second)
	defer cancel()
	reply, _, err = s.waitForArm(feedbackCtx, awaitFeedback)
	return reply, err
}
