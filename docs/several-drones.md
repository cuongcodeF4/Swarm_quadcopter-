# Flying several drones

Drones are kept apart by place, not by timing. It therefore also works when all of them return at
the same moment, for example because the ground station fails.

| Rule | Why |
|---|---|
| Each drone has a **lane**: its block of lines, with its own landing point at the line end nearest the launch point | Drones never share airspace while they survey, return or land |
| Lanes are convex and at least 10 m apart | The straight way back from anywhere in a lane stays inside it |
| Only one drone at a time is outside the lanes. The next one starts its motors when the one before has reached its first waypoint | Drones can wait 3 m apart at the launch point |
| The way out, and every way back from it, stays at least 10 m from every lane that is already in use | A returning drone cannot meet a departing one |
| The flight controller holds the lane as a fence, 5 m around it, and the way out. A drone that leaves both returns to its landing point | It works without the ground station. The fences of two lanes do not overlap |
| The program warns when two drones in the air are less than 8 m apart, whatever their heights | The pilots can take over. The program itself does not steer |
| Each drone also has its own transit altitude | Another barrier, in case the others fail |

A plan that breaks a rule is refused, and the message names the two drones. The way out is checked
again from where the drones really stand.

10 m allows for two GPS errors of 3 m, the size of a drone, and wind.

## In the field

1. Run `plan`. It prints the landing point of each drone and the order of take-off.
2. Put the drones in a row at the launch point, **at least 3 m apart**, 5 m if there is room. Their order in the row does not matter.
3. Mark the landing points and keep them clear. Check that a drone can land there: no ditch, water or tall crop.
4. Run `fly`. All drones must be ready before the program asks for `FLY`.
5. Stay away from the row until the last drone has left. The motors of a waiting drone start without another question.
6. Collect each drone at its landing point.

If a drone cannot arm or does not reach its lane, the ones after it stay on the ground. The same happens after a
distance warning, or when a pilot takes over any drone. Drones that are already in their lanes finish their survey.

**If a drone was not started:** wait until every other drone has landed and its propellers stand still. Do not start the
missing drone alone with a shorter fleet file while others fly: it would get a plan for the whole area.

**For another flight:** put all drones back in the row with charged batteries and run `fly` again. All lanes are flown again.

A single drone still lands where it took off.

## What was tested

- A calculation over 9 areas with 2 to 4 drones, in which all drones return at once at any moment: never closer than 10 m.
- A simulated drone that was pushed out of its lane returned to its landing point by itself.
- Three simulated drones on the example area in 8 m/s wind: no false alarm of the fence or the warning.
- Three simulated drones, 3 m apart, on the example area: a normal flight, and the ground station
  switched off while the last drone climbs, flies out, or surveys. The closest two came in the air
  was 22.7 m, and each landed within 5 cm of its landing point. The simulator has almost no GPS error.

## Not covered

- **Wind above 8 m/s.** At 12 m/s the simulated drone could not hold its lane. The X650 has not been measured.
- **The fence does not keep a drone out of every other lane.** Its way out stays allowed for the whole flight, and may cross the
  lanes of drones that take off later.
- **A drone that is out of control**, for example after a motor or compass failure. Each drone needs a pilot with a radio control.
- **"Battery critical" lands the drone where it is.** On the way out that can be outside its lane.
- **A warning is not a rescue.** It needs the link to both drones, and a pilot who reacts.
- **The distance between the drones on the ground.** GPS is not good enough to check 3 m.
- Two copies of the program at the same time: they do not know about each other.
