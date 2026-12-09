package bridge_test

import (
	"context"
	"os"
	"path/filepath"
	"testing"
	"time"

	"robotending/management/internal/bridge"
)

func TestBridgeDeadlineAndProtocol(t *testing.T) {
	binary := filepath.Join(t.TempDir(), "fake bridge")
	script := "#!/bin/sh\ncase \"$1\" in\nstatus) printf '{\"ok\":true,\"output\":\"ready\"}' ;;\nstart) sleep 30 ;;\n*) printf 'broken JSON' ;;\nesac\n"
	if err := os.WriteFile(binary, []byte(script), 0700); err != nil {
		t.Fatal(err)
	}
	client := bridge.Client{Binary: binary}
	reply, err := client.Run(context.Background(), "status")
	if err != nil || !reply.OK || reply.Output != "ready" {
		t.Fatalf("invalid reply: %+v %v", reply, err)
	}
	if _, err := client.Run(context.Background(), "invalid"); err == nil {
		t.Fatal("accepted malformed JSON")
	}
	ctx, cancel := context.WithTimeout(context.Background(), 100*time.Millisecond)
	defer cancel()
	started := time.Now()
	if _, err := client.Run(ctx, "start"); err == nil {
		t.Fatal("expected deadline failure")
	}
	if time.Since(started) > 3*time.Second {
		t.Fatal("descendant process kept output pipes open after cancellation")
	}
}
