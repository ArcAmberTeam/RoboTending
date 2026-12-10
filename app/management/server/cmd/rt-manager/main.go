package main

import (
	"context"
	"encoding/json"
	"flag"
	"log"
	"net"
	"net/http"
	"os"
	"os/signal"
	"path/filepath"
	"syscall"
	"time"

	"robotending/management/internal/api"
	"robotending/management/internal/bridge"
	"robotending/management/internal/handlingconfig"
)

func main() {
	binary := flag.String("bridge", "", "Absolute path to Rust bridge")
	flag.Parse()
	token := os.Getenv("RT_MANAGER_TOKEN")
	if token == "" || !filepath.IsAbs(*binary) {
		log.Fatal("Set RT_MANAGER_TOKEN and --bridge to an absolute path")
	}
	listener, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		log.Fatal(err)
	}
	settings, err := handlingconfig.New()
	if err != nil {
		log.Fatal(err)
	}
	defer settings.Close()
	server := &http.Server{
		Handler:           api.New(bridge.Client{Binary: *binary}, token, settings),
		ReadHeaderTimeout: 5 * time.Second, IdleTimeout: 30 * time.Second,
	}
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	shutdownDone := make(chan struct{})
	go func() {
		defer close(shutdownDone)
		<-ctx.Done()
		deadline, cancel := context.WithTimeout(context.Background(), 95*time.Second)
		defer cancel()
		_ = server.Shutdown(deadline)
	}()
	_ = json.NewEncoder(os.Stdout).Encode(map[string]string{"address": "http://" + listener.Addr().String()})
	if err := server.Serve(listener); err != nil && err != http.ErrServerClosed {
		log.Fatal(err)
	}
	// Shutdown closes the listener before active operations finish.
	<-shutdownDone
}
