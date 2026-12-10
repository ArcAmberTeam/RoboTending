package api

import (
	"context"
	"fmt"
	"robotending/management/internal/bridge"
	"time"
)

func (s *server) connectVision(ctx context.Context) (bridge.Reply, error) {
	reply, err := s.station.Run(ctx, "vision")
	if err != nil {
		return bridge.Reply{}, fmt.Errorf("启动视觉服务失败：%w", err)
	}
	if !reply.OK {
		return bridge.Reply{}, fmt.Errorf("启动视觉服务失败：%s", reply.Output)
	}
	waiting, cancel := context.WithTimeout(ctx, 15*time.Second)
	defer cancel()
	for {
		reply, err = s.station.Control(waiting, []byte(`{"action":"camera_list"}`))
		if err == nil && reply.OK {
			return reply, nil
		}
		select {
		case <-waiting.Done():
			return bridge.Reply{}, fmt.Errorf("等待摄像头服务超时：%w", waiting.Err())
		case <-time.After(250 * time.Millisecond):
		}
	}
}
