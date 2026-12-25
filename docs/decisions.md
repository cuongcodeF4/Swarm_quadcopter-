# Design decisions

Each row gives the choice, the reason and its cost. Add new decisions at the end. When one is
replaced, mark it as replaced instead of deleting it.

| # | Decision | Why | Cost |
|---|---|---|---|
| 1 | **The mission runs on the flight controller.** Upload a complete mission. The ground station only watches the flight | The drone must come home even if the ground station, the radio or the onboard computer fails | The plan cannot change in flight, and drones cannot react to each other |
| 2 | **No commands during the flight.** After the start, the program sends only heartbeats. Ctrl+C stops them, and the drone's own failsafe brings it back | The same tested path covers Ctrl+C, a crashed program and a lost link | The return starts about 5 seconds late, and does not start if another ground station with the same ID is connected |
| 3 | **Read everything back.** Each setting and mission item is read from the drone and compared before flying | A sent message is not proof that it arrived or was accepted | Upload takes longer |
| 4 | **Separate drones by area and height.** Each drone gets its own block of lines, and its own transit altitude above survey height | It needs no communication between drones and also works during an automatic return | The altitude limit caps the number of drones. Climbs and descents are not covered, see [known risk 1](mission-and-safety.md#1-climbing-drones-pass-through-each-others-transit-altitudes) |
| 5 | **The tool sets the failsafes itself.** Every upload writes all safety parameters | ArduPilot ships with the ground station failsafe, battery failsafe and fence switched off. A used drone can also have settings that quietly break the return | Values set by hand are overwritten, and rally points are deleted. ArduPilot Copter 4.7 or newer is required, because parameter names changed |
| 6 | **No default values in the configuration.** Every setting is required and unknown names are refused | A typing mistake must not turn into a wrong flight | Slightly longer files |
| 7 | **Flat-earth coordinates.** Plan in local metres around the launch point | Simple, and distances are within 0.7 % of the real ones | Not suitable for much larger areas |
| 8 | **Two GNSS receivers.** The M10 is used only for flying. A separate F9P-class receiver on the LiDAR payload is used only for the map, and is wired to the onboard computer | Flying does not depend on the payload | One more receiver and antenna to carry and mount |
| 9 | **The MQTT project is kept, but not used.** The original project moved to `legacy/`, and the new tool talks MAVLink directly to each drone | The Raspberry Pi version of the old project ignores emergency stop. It stays for reference only | Nothing from it is reused |
| 10 | **Blocks are chosen by flight time.** Try each edge direction and every split into neighbouring lines. Keep the one that brings the last drone back first, and among those the one with the least flying in total | Splitting by line length ignored the way out and back. In the example area with three drones the longest flight drops from 5.6 to 4.9 minutes and the total distance from 3046 m to 2528 m | The times are estimates without wind. The directions of the edges are the only ones tried |
