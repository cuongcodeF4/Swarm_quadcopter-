"""Command line: plan, upload or fly a survey."""

import argparse
import sys
import threading
from concurrent.futures import ThreadPoolExecutor, wait

from .config import ConfigError, load_fleet, load_survey
from .geometry import distance_m
from .planner import PlanError, plan
from .vehicle import Vehicle, VehicleError

REPORT_EVERY_S = 10.0
LANDING_ERROR_M = 5.0
READY_TIMEOUT_S = 60.0
RECHECK_TIMEOUT_S = 5.0


def main(argv=None):
    parser = argparse.ArgumentParser(prog="swarm-survey")
    parser.add_argument(
        "command", choices=["plan", "upload", "fly"],
        help="plan: show the routes; upload: also write and check them on the drones; fly: also start them",
    )
    parser.add_argument("survey", help="survey file, e.g. config/survey.example.toml")
    parser.add_argument("fleet", help="fleet file, e.g. config/fleet.toml")
    args = parser.parse_args(argv)
    try:
        return _run(args.command, load_survey(args.survey), load_fleet(args.fleet))
    except (ConfigError, PlanError, VehicleError, OSError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1


def _run(command, survey, drones):
    routes = plan(survey, len(drones))
    for drone, route in zip(drones, routes):
        print(
            f"drone {drone.id}: {len(route.waypoints) // 2} lines, {route.length_m:.0f} m, "
            f"about {route.duration_s / 60:.1f} min, transit at {route.transit_altitude_m:g} m"
        )
    if command == "plan":
        return 0

    vehicles = []
    try:
        for drone, route in zip(drones, routes):
            vehicle = Vehicle(drone)
            vehicles.append(vehicle)
            vehicle.prepare(route, survey)
            print(f"drone {drone.id}: safety settings and mission written and checked")
        if command == "upload":
            return 0
        print("waiting until every drone is ready")
        if not _on_all(vehicles, lambda vehicle: vehicle.get_ready(READY_TIMEOUT_S)):
            print("no drone was started")
            return 1
        if input("Propellers clear? Type FLY to arm and take off: ").strip() != "FLY":
            print("not started")
            return 1
        if not _arm_all(vehicles):
            print("no drone was started")
            return 1
        return _fly(vehicles)
    except KeyboardInterrupt:  # in flight, _fly() handles it
        print("stopped: no drone was started")
        return 1
    finally:
        for vehicle in vehicles:
            vehicle.close()


def _on_all(vehicles, step):
    """Do one step on every drone at the same time. True if it worked on all of them."""

    def attempt(vehicle, step):
        try:
            step(vehicle)
            return True
        except VehicleError as error:
            print(f"error: {error}", file=sys.stderr)
            return False

    with ThreadPoolExecutor(len(vehicles)) as pool:
        attempts = [pool.submit(attempt, vehicle, step) for vehicle in vehicles]
        working = dict.fromkeys(vehicles, True)
        while wait(attempts, timeout=0.02).not_done:
            for vehicle, done in zip(vehicles, attempts):
                if working[vehicle] and done.done():
                    working[vehicle] = done.result() and attempt(vehicle, Vehicle.keep_alive)
    return all(working.values()) and all(done.result() for done in attempts)


def _arm_all(vehicles):
    """Arm every drone, or leave every drone disarmed."""
    armed = False
    try:
        # Check again: something may have changed while the operator was deciding.
        armed = (
            _on_all(vehicles, lambda vehicle: vehicle.get_ready(RECHECK_TIMEOUT_S))
            and _on_all(vehicles, Vehicle.arm)
            and all(vehicle.armed for vehicle in vehicles)
        )
    finally:  # also after Ctrl+C
        if not armed:
            _on_all(vehicles, Vehicle.disarm)
    return armed


def _fly(vehicles):
    stop = threading.Event()
    try:
        with ThreadPoolExecutor(len(vehicles)) as pool:
            try:
                flights = [pool.submit(_fly_one, vehicle, stop) for vehicle in vehicles]
                return 0 if all([flight.result() for flight in flights]) else 1
            except KeyboardInterrupt:
                # Without our heartbeat every drone returns after FS_GCS_TIMEOUT,
                # unless another ground station with the same id is connected.
                print("stopped: drones return by their ground station failsafe", file=sys.stderr)
                stop.set()
                return 1
    except KeyboardInterrupt:  # pressed again while the threads end
        return 1


def _fly_one(vehicle, stop):
    name = f"drone {vehicle.drone.id}"
    last = {"report": None, "time": 0.0}

    def report(status):
        state = (status.mode, status.link_ok)
        if state != last["report"] or status.time_s - last["time"] >= REPORT_EVERY_S:
            last.update(report=state, time=status.time_s)
            link = "" if status.link_ok else ", LINK LOST"
            print(f"{name}: {status.mode}, item {status.mission_item}, {status.height_m:.0f} m{link}")

    try:
        vehicle.begin()
        result = vehicle.supervise(report, stop.is_set)
    except VehicleError as error:
        if not stop.is_set():  # after Ctrl+C the link may be closed already
            print(f"error: {error}", file=sys.stderr)
        return False
    away = distance_m(vehicle.home, (result.lat, result.lon))
    if away > LANDING_ERROR_M:
        print(f"{name}: NOT AT THE LAUNCH POINT, disarmed {away:.0f} m away at {result.lat:.7f}, {result.lon:.7f}")
        return False
    print(f"{name}: survey {'complete' if result.completed else 'NOT COMPLETE'}, landed")
    return result.completed
