# Design decisions

Each entry gives the choice, the reason and its cost. Add new decisions at the end. When one is
replaced, mark it as replaced instead of deleting it.

### 1. The mission runs on the flight controller

**Decision:** Upload a complete mission. The ground station only watches the flight.
**Why:** The drone must come home even if the ground station, the radio or the onboard computer fails.
**Cost:** The plan cannot change in flight, and drones cannot react to each other.

### 2. No commands during the flight

**Decision:** After the start, the program sends only heartbeats. Ctrl+C stops them, and the drone's
own failsafe brings it back.
**Why:** The same tested path covers Ctrl+C, a crashed program and a lost link.
**Cost:** The return starts about 5 seconds late, and does not start if another ground station with the same ID is connected.

### 3. Read everything back

**Decision:** Each setting and mission item is read from the drone and compared before flying.
**Why:** A sent message is not proof that it arrived or was accepted.
**Cost:** Upload takes longer.

### 4. Separate drones by area and height

**Decision:** Each drone gets its own block of lines, and its own transit altitude above survey height.
**Why:** It needs no communication between drones and also works during an automatic return.
**Cost:** The altitude limit caps the number of drones. Climbs and descents are not covered, see
[known risk 1](mission-and-safety.md#1-climbing-drones-pass-through-each-others-transit-altitudes).

### 5. The tool sets the failsafes itself

**Decision:** Every upload writes all safety parameters.
**Why:** ArduPilot ships with the ground station failsafe, battery failsafe and fence switched off. A used drone can
also have settings that quietly break the return.
**Cost:** Values set by hand are overwritten, and rally points are deleted. ArduPilot Copter 4.7 or newer is required, because parameter names changed.

### 6. No default values in the configuration

**Decision:** Every setting is required and unknown names are refused.
**Why:** A typing mistake must not turn into a wrong flight.
**Cost:** Slightly longer files.

### 7. Flat-earth coordinates

**Decision:** Plan in local metres around the launch point.
**Why:** Simple, and accurate to centimetres over a few kilometres.
**Cost:** Not suitable for much larger areas.

### 8. Two GNSS receivers

**Decision:** The M10 is used only for flying. A separate F9P-class receiver on the LiDAR payload is
used only for the map, and is wired to the onboard computer.
**Why:** Flying does not depend on the payload.
**Cost:** One more receiver and antenna to carry and mount.

### 9. The MQTT project is kept, but not used

**Decision:** The original project moved to `legacy/`, and the new tool talks MAVLink directly to each drone.
**Why:** The Raspberry Pi version of the old project ignores emergency stop. It stays for reference only.
**Cost:** Nothing from it is reused.

### 10. Blocks are chosen by flight time

**Decision:** Try each edge direction and every split into neighbouring lines. Keep the one that brings the last drone
back first, and among those the one with the least flying in total.
**Why:** Splitting by line length ignored the way out and back. In the example area with three drones the longest flight
drops from 5.6 to 4.9 minutes and the total distance from 3046 m to 2528 m.
**Cost:** The times are estimates without wind. The directions of the edges are the only ones tried.
