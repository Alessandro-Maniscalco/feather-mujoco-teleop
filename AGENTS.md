# Feather Quest operation

- Treat a request to start Feather as MuJoCo on the operator's available supported computer. Use the same-Wi-Fi route by default. Use the USB loopback route when the user asks to test by cable. Choose LiveKit Cloud when explicitly requested. Follow [the Quest setup guide](docs/QUEST_4310_SETUP.md) and run the individual steps for the selected route.
- Use the 5080 only for Alessandro's own tests or when the operator explicitly identifies it. The supported simulator owner currently runs on Linux. macOS can run the LiveKit operator relay and ADB.
- Keep the LiveKit API secret on the signing computer. Share the room-scoped invite with only its intended relay. Keep invites, TLS pairing files, model inputs and logs out of commits and chat output.
- For a connected Quest, verify the foreground browser tab against the current owner epoch. Check advancing video, a current clock proof, fresh control feedback and a healthy control stream before reporting readiness. Opening the browser or checking the host HTTP port alone is insufficient. Start Disabled and require a fresh Y press after a rejoin. Use a fresh output directory per run.
- Direct Feather requires an explicit request, an authorized SSH connection to the robot, and the site-approved owner and commissioning procedure in [Feather Edge](feather-edge/README.md). Motion authority stays on the robot.
