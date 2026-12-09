# Management application

Read `README.md` and `desktop/src/packages/README.md` before changing boundaries.

The renderer receives ManagerAPI through preload in Electron or the browser
transport during Vite development. Electron and Vite use the Node-only runtime
entry point to own the Go process. Browser requests use the local Vite proxy;
backend credentials must stay in the Node process.
Go owns HTTP validation, deadlines and command serialization. Rust owns station
integration through RT_Cli, ROS CLI and operating system interfaces.

Run `npm run check` and `npm run build` in `desktop`, `go test ./...` in `server`,
and `cargo test` in `bridge`. Tests must use fake station commands.
