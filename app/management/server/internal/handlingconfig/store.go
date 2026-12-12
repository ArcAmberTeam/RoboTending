// Package handlingconfig owns local MySQL settings shared with the ROS reader.
package handlingconfig

import (
	"context"
	"database/sql"
	"errors"
	"fmt"
	"math"
	"os"
	"strconv"
	"time"

	"github.com/go-sql-driver/mysql"
)

const DefaultSpeed = 14.0
const MinSpeed = 1.0
const MaxSpeed = 14.0 // Requested handling rate; ROS also applies the physical trajectory limit.

type Settings struct {
	SpeedDegS    float64 `json:"speedDegS"`
	MinSpeedDegS float64 `json:"minSpeedDegS"`
	MaxSpeedDegS float64 `json:"maxSpeedDegS"`
}

func Values(speed float64) (Settings, error) {
	if math.IsNaN(speed) || math.IsInf(speed, 0) || speed < MinSpeed || speed > MaxSpeed {
		return Settings{}, fmt.Errorf("机械臂速度必须为 %.0f–%.0f °/s", MinSpeed, MaxSpeed)
	}
	return Settings{speed, MinSpeed, MaxSpeed}, nil
}

type Store struct{ db *sql.DB }

func New() (*Store, error) {
	env := func(key, fallback string) string {
		if value := os.Getenv(key); value != "" {
			return value
		}
		return fallback
	}
	config := mysql.NewConfig()
	config.Net, config.Addr = "unix", env("ROBOTENDING_MYSQL_SOCKET", "/var/run/mysqld/mysqld.sock")
	config.User = env("ROBOTENDING_MYSQL_USER", "rt_station_"+strconv.Itoa(os.Getuid()))
	config.DBName = env("ROBOTENDING_MYSQL_DATABASE", "robotending")
	config.Timeout, config.ReadTimeout, config.WriteTimeout = time.Second, time.Second, time.Second
	connector, err := mysql.NewConnector(config)
	if err != nil {
		return nil, err
	}
	db := sql.OpenDB(connector) // Connect lazily: an offline DB must not prevent stop/hold.
	db.SetMaxOpenConns(2)
	db.SetMaxIdleConns(1)
	db.SetConnMaxLifetime(time.Minute)
	return &Store{db}, nil
}

func (s *Store) Close() error { return s.db.Close() }

func (s *Store) Load(ctx context.Context) (Settings, error) {
	var speed float64
	err := s.db.QueryRowContext(ctx, "SELECT speed_deg_s FROM handling_settings WHERE id = 1").Scan(&speed)
	if errors.Is(err, sql.ErrNoRows) {
		speed, err = DefaultSpeed, nil
	}
	if err != nil {
		return Settings{}, fmt.Errorf("读取本地 MySQL 速度失败：%w", err)
	}
	return Values(speed)
}

func (s *Store) Save(ctx context.Context, speed float64) (Settings, error) {
	result, err := Values(speed)
	if err != nil {
		return Settings{}, err
	}
	_, err = s.db.ExecContext(ctx, "INSERT INTO handling_settings (id, speed_deg_s) VALUES (1, ?) ON DUPLICATE KEY UPDATE speed_deg_s = VALUES(speed_deg_s)", speed)
	if err != nil {
		return Settings{}, fmt.Errorf("保存本地 MySQL 速度失败：%w", err)
	}
	return result, nil
}
