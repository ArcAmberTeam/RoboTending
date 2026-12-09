// Package bridge invokes the Rust station adapter through its JSON interface.
package bridge

import (
	"bytes"
	"context"
	"encoding/json"
	"fmt"
	"io"
	"os/exec"
	"syscall"
	"time"
)

type Reply struct {
	OK     bool            `json:"ok"`
	Output string          `json:"output"`
	Data   json.RawMessage `json:"data,omitempty"`
}

type Client struct{ Binary string }

type limitedBuffer struct{ bytes.Buffer }

func (b *limitedBuffer) Write(data []byte) (int, error) {
	size := len(data)
	remaining := 2*1024*1024 - b.Len()
	if remaining > 0 {
		_, _ = b.Buffer.Write(data[:min(size, remaining)])
	}
	return size, nil
}

func (c Client) Run(ctx context.Context, command string) (Reply, error) {
	return c.run(ctx, command, nil)
}

func (c Client) Control(ctx context.Context, input []byte) (Reply, error) {
	return c.run(ctx, "operator", bytes.NewReader(input))
}

func (c Client) run(ctx context.Context, command string, input io.Reader) (Reply, error) {
	process := exec.CommandContext(ctx, c.Binary, command)
	process.Stdin = input
	process.SysProcAttr = &syscall.SysProcAttr{Setpgid: true}
	process.Cancel = func() error { return syscall.Kill(-process.Process.Pid, syscall.SIGKILL) }
	process.WaitDelay = time.Second
	var output, errors limitedBuffer
	process.Stdout, process.Stderr = &output, &errors
	if err := process.Run(); err != nil {
		if ctx.Err() != nil {
			return Reply{}, fmt.Errorf("station command timed out or was cancelled: %w", ctx.Err())
		}
		return Reply{}, fmt.Errorf("Rust bridge failed: %w %s", err, errors.String())
	}
	var reply Reply
	if err := json.Unmarshal(output.Bytes(), &reply); err != nil {
		return Reply{}, fmt.Errorf("invalid Rust bridge response: %w", err)
	}
	return reply, nil
}
