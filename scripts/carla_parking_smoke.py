#!/usr/bin/env python3
"""M1-VLN-CARLA-01A: minimal drivability smoke test for the UndergroundCarPark map.

Run against a live CARLA 0.10 server started from the CARLA UE5 fork package:

    /home/gaosong/workspace/.venv-carla010/bin/python scripts/carla_parking_smoke.py

The script loads Carla/Maps/UndergroundCarPark, spawns vehicle.dodge.charger,
and verifies spawn/state readback, low-speed straight driving, left/right turns,
ground support, wall collision and pillar/curb blocking. Evidence screenshots and
result.json are written to --output-dir.
"""

import argparse
import json
import math
import os
import sys
import time

import carla

MAP_NAME = "UndergroundCarPark"
VEHICLE_BP = "vehicle.dodge.charger"
SPAWN_INDEX = 0
FIXED_DT = 0.05
CAM_W, CAM_H = 1280, 720


def check(results, name, ok, detail):
    results["checks"].append({"name": name, "pass": bool(ok), "detail": detail})
    print("[%s] %s: %s" % ("PASS" if ok else "FAIL", name, detail))


def look_at(loc, target):
    dx, dy, dz = target.x - loc.x, target.y - loc.y, target.z - loc.z
    yaw = math.degrees(math.atan2(dy, dx))
    pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
    return carla.Transform(loc, carla.Rotation(pitch=pitch, yaw=yaw))


class Runner:
    def __init__(self, host, port, out_dir):
        self.client = carla.Client(host, port)
        self.client.set_timeout(120.0)
        self.map_loaded = self.client.load_world(MAP_NAME)
        self.world = self.client.get_world()
        self.settings = self.world.get_settings()
        self.original_settings = {
            "synchronous_mode": self.settings.synchronous_mode,
            "no_rendering_mode": self.settings.no_rendering_mode,
            "fixed_delta_seconds": self.settings.fixed_delta_seconds,
            "substepping": self.settings.substepping,
            "max_substeps": self.settings.max_substeps,
            "max_substep_delta_time": self.settings.max_substep_delta_time,
        }
        self.settings.synchronous_mode = True
        self.settings.fixed_delta_seconds = FIXED_DT
        self.world.apply_settings(self.settings)
        self.spawn_points = self.world.get_map().get_spawn_points()
        self.out_dir = out_dir
        os.makedirs(out_dir, exist_ok=True)
        self.actors = []
        self.cam_bp = self.world.get_blueprint_library().find("sensor.camera.rgb")
        self.cam_bp.set_attribute("image_size_x", str(CAM_W))
        self.cam_bp.set_attribute("image_size_y", str(CAM_H))
        self.cam_bp.set_attribute("fov", "90")

    def close(self):
        for actor in reversed(self.actors):
            try:
                if actor.is_alive:
                    actor.destroy()
            except RuntimeError:
                pass
        restored = self.world.get_settings()
        for key, value in self.original_settings.items():
            setattr(restored, key, value)
        self.world.apply_settings(restored)

    def tick(self, n=1):
        for _ in range(n):
            self.world.tick()

    def spawn(self, transform):
        bp = self.world.get_blueprint_library().find(VEHICLE_BP)
        vehicle = self.world.try_spawn_actor(bp, transform)
        if vehicle is None:
            raise RuntimeError("spawn failed at %s" % transform.location)
        self.actors.append(vehicle)
        events = []
        sensor = self.world.spawn_actor(
            self.world.get_blueprint_library().find("sensor.other.collision"),
            carla.Transform(), attach_to=vehicle)
        sensor.listen(events.append)
        self.actors.append(sensor)
        return vehicle, events

    def state(self, vehicle):
        t = vehicle.get_transform()
        v = vehicle.get_velocity()
        c = vehicle.get_control()
        return {
            "t": round(self.world.get_snapshot().timestamp.elapsed_seconds, 2),
            "x": round(t.location.x, 3),
            "y": round(t.location.y, 3),
            "z": round(t.location.z, 3),
            "yaw": round(t.rotation.yaw, 3),
            "speed_kmh": round(math.hypot(v.x, v.y) * 3.6, 2),
            "throttle": round(c.throttle, 2),
            "brake": round(c.brake, 2),
            "steer": round(c.steer, 2),
        }

    def ray(self, begin, end):
        hits = self.world.cast_ray(begin, end)
        return hits[0].location if hits else None

    def floor_z(self, x, y, z=7.0):
        hit = self.ray(carla.Location(x, y, z), carla.Location(x, y, z - 3.0))
        return round(hit.z, 2) if hit else None

    def capture(self, name, attach_to=None, transform=None):
        if transform is None:
            if attach_to is not None:
                transform = carla.Transform(
                    carla.Location(x=-5.5, y=0, z=2.4), carla.Rotation(pitch=-8))
            else:
                transform = carla.Transform()
        camera = self.world.spawn_actor(self.cam_bp, transform, attach_to=attach_to)
        images = []
        camera.listen(images.append)
        self.tick(15)
        camera.stop()
        if images:
            path = os.path.join(self.out_dir, name)
            images[-1].save_to_disk(path)
            print("  saved", path)
        camera.destroy()
        return os.path.join(self.out_dir, name) if images else None

    def drive_until(self, vehicle, throttle, predicate, max_ticks=800):
        vehicle.apply_control(carla.VehicleControl(throttle=throttle))
        traj = []
        for _ in range(max_ticks):
            self.tick()
            st = self.state(vehicle)
            if len(traj) == 0 or st["t"] - traj[-1]["t"] >= 0.5:
                traj.append(st)
            if predicate(vehicle):
                break
        vehicle.apply_control(carla.VehicleControl(brake=1.0))
        self.tick(40)
        return traj

    def stop(self, vehicle):
        vehicle.apply_control(carla.VehicleControl(brake=1.0, steer=0.0))
        for _ in range(200):
            self.tick()
            if self.state(vehicle)["speed_kmh"] < 0.2:
                break
        self.tick(10)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--output-dir", default=None)
    args = parser.parse_args()

    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out_dir = args.output_dir or os.path.join(repo_root, "docs", "evidence", "carla-01a")
    results = {"checks": [], "tests": {}, "evidence": []}

    runner = Runner(args.host, args.port, out_dir)
    try:
        world = runner.world
        carla_map = world.get_map()
        results["meta"] = {
            "server_version": runner.client.get_server_version(),
            "map": carla_map.name,
            "spawn_points": len(runner.spawn_points),
            "topology_edges": len(carla_map.get_topology()),
            "fixed_delta_seconds": FIXED_DT,
        }
        print("server", runner.client.get_server_version(), "| map", carla_map.name,
              "| spawn points", len(runner.spawn_points))

        check(results, "A.map_load", carla_map.name.endswith(MAP_NAME),
              "loaded %s" % carla_map.name)
        check(results, "A.spawn_points", len(runner.spawn_points) >= 1,
              "%d spawn points" % len(runner.spawn_points))

        # ---------- B: spawn, settle, read real vehicle state ----------
        sp = runner.spawn_points[SPAWN_INDEX]
        floor = runner.floor_z(sp.location.x, sp.location.y)
        vehicle, events = runner.spawn(sp)
        runner.tick(40)
        st = runner.state(vehicle)
        results["tests"]["spawn"] = {"spawn_point": SPAWN_INDEX, "state": st, "floor_z": floor}
        results["evidence"].append(runner.capture("01_spawn_state.png", attach_to=vehicle))
        check(results, "B.spawn_and_state",
              abs(st["z"] - 5.79) < 0.15 and floor is not None and abs(floor - 5.80) < 0.05,
              "settled at z=%.2f on floor z=%.2f" % (st["z"], floor))
        check(results, "B.state_readback",
              all(isinstance(st[k], (int, float)) for k in
                  ("x", "y", "z", "yaw", "speed_kmh", "throttle", "brake", "steer")),
              "transform/velocity/control readable (speed %.2f km/h)" % st["speed_kmh"])
        vehicle.destroy()

        # ---------- C1: low-speed straight ----------
        vehicle, events = runner.spawn(sp)
        runner.tick(40)
        start = runner.state(vehicle)
        traj = runner.drive_until(
            vehicle, 0.35,
            lambda v: v.get_transform().location.x >= start["x"] + 13.5)
        end = runner.state(vehicle)
        zs = [p["z"] for p in traj]
        results["tests"]["straight"] = {"start": start, "end": end, "trajectory": traj}
        results["evidence"].append(runner.capture("02_straight_13m.png", attach_to=vehicle))
        check(results, "C.straight_distance",
              end["x"] - start["x"] >= 12.0 and abs(end["yaw"] - start["yaw"]) < 3.0,
              "dx=%.2f m, yaw drift=%.2f deg" % (end["x"] - start["x"], end["yaw"] - start["yaw"]))
        check(results, "C.straight_ground_contact",
              max(zs) - min(zs) < 0.15 and 5.65 <= min(zs) and max(zs) <= 5.95,
              "z range %.3f..%.3f during straight" % (min(zs), max(zs)))
        vehicle.destroy()

        # ---------- C2: right turn into the southern aisle ----------
        vehicle, events = runner.spawn(sp)
        runner.tick(40)
        runner.drive_until(vehicle, 0.35, lambda v: v.get_transform().location.x >= -10.2,
                           max_ticks=400)
        runner.stop(vehicle)
        turn_start = runner.state(vehicle)
        vehicle.apply_control(carla.VehicleControl(throttle=0.34, steer=-0.65))
        turn_end = turn_start
        for _ in range(400):
            runner.tick()
            turn_end = runner.state(vehicle)
            if turn_end["yaw"] - turn_start["yaw"] <= -84.0:
                break
        vehicle.apply_control(carla.VehicleControl(brake=1.0, steer=0.0))
        runner.tick(30)
        right_shot = runner.capture("03_turn_right_90.png", attach_to=vehicle)
        vehicle.apply_control(carla.VehicleControl(throttle=0.40))
        runner.tick(80)
        vehicle.apply_control(carla.VehicleControl(brake=1.0))
        runner.tick(30)
        exit_st = runner.state(vehicle)
        results["tests"]["turn_right"] = {
            "start": turn_start, "at_90": turn_end, "exit": exit_st,
            "collision_count": len(events),
            "collisions": [e.other_actor.type_id if e.other_actor else None for e in events[:3]],
        }
        results["evidence"].append(right_shot)
        results["evidence"].append(runner.capture("04_turn_right_exit.png", attach_to=vehicle))
        check(results, "C.turn_right_angle",
              turn_end["yaw"] - turn_start["yaw"] <= -80.0,
              "yaw %.2f -> %.2f (%.2f deg)" % (turn_start["yaw"], turn_end["yaw"],
                                                turn_end["yaw"] - turn_start["yaw"]))
        check(results, "C.turn_right_clear",
              len(events) == 0 and exit_st["y"] <= -12.0 and 5.65 <= exit_st["z"] <= 5.95,
              "no collision, exit=(%.2f,%.2f,%.2f)" % (exit_st["x"], exit_st["y"], exit_st["z"]))
        vehicle.destroy()

        # ---------- C3: left turn, braked at 90 deg ----------
        vehicle, events = runner.spawn(sp)
        runner.tick(40)
        runner.drive_until(vehicle, 0.35, lambda v: v.get_transform().location.x >= -10.2,
                           max_ticks=400)
        runner.stop(vehicle)
        turn_start = runner.state(vehicle)
        vehicle.apply_control(carla.VehicleControl(throttle=0.34, steer=0.65))
        turn_end = turn_start
        for _ in range(400):
            runner.tick()
            turn_end = runner.state(vehicle)
            if turn_end["yaw"] - turn_start["yaw"] >= 84.0:
                break
        vehicle.apply_control(carla.VehicleControl(brake=1.0, steer=0.0))
        runner.tick(40)
        left_st = runner.state(vehicle)
        results["tests"]["turn_left"] = {
            "start": turn_start, "at_90": turn_end, "final": left_st,
            "collision_count": len(events),
            "collisions": [e.other_actor.type_id if e.other_actor else None for e in events[:3]],
        }
        results["evidence"].append(runner.capture("05_turn_left_90.png", attach_to=vehicle))
        check(results, "C.turn_left_angle",
              turn_end["yaw"] - turn_start["yaw"] >= 80.0 and len(events) == 0,
              "yaw %.2f -> %.2f (%.2f deg), collisions=%d" % (
                  turn_start["yaw"], turn_end["yaw"],
                  turn_end["yaw"] - turn_start["yaw"], len(events)))
        vehicle.destroy()

        # ---------- D1: static wall collision ----------
        wall_hit = runner.ray(carla.Location(-20, -7, 6.2), carla.Location(30, -7, 6.2))
        vehicle, events = runner.spawn(sp)
        runner.tick(40)
        vehicle.apply_control(carla.VehicleControl(throttle=0.40))
        for _ in range(800):
            runner.tick()
            if events or vehicle.get_transform().location.x > 20.5:
                break
        vehicle.apply_control(carla.VehicleControl(brake=1.0))
        runner.tick(40)
        wall_st = runner.state(vehicle)
        results["tests"]["wall_collision"] = {
            "ray_wall_x": round(wall_hit.x, 2) if wall_hit else None,
            "final": wall_st,
            "collision_count": len(events),
            "collisions": [(e.other_actor.type_id if e.other_actor else None,
                            round(e.normal_impulse.x, 1)) for e in events[:3]],
        }
        results["evidence"].append(runner.capture("06_wall_collision.png", attach_to=vehicle))
        check(results, "D.wall_collision",
              len(events) > 0 and wall_st["x"] < 21.0,
              "collision with %s, stopped x=%.2f before wall x=%.2f" % (
                  events[0].other_actor.type_id if events and events[0].other_actor else "none",
                  wall_st["x"], wall_hit.x if wall_hit else float("nan")))
        vehicle.destroy()

        # ---------- D2: pillar/curb blocking under sustained throttle ----------
        pillar_tf = carla.Transform(carla.Location(x=1.38, y=-7.0, z=6.7),
                                    carla.Rotation(yaw=-90))
        face = runner.ray(carla.Location(1.38, -7.0, 6.9), carla.Location(1.38, -50.0, 6.9))
        vehicle, events = runner.spawn(pillar_tf)
        runner.tick(40)
        start = runner.state(vehicle)
        vehicle.apply_control(carla.VehicleControl(throttle=0.75))
        y_min = start["y"]
        for _ in range(140):
            runner.tick()
            y_min = min(y_min, vehicle.get_transform().location.y)
        vehicle.apply_control(carla.VehicleControl(brake=1.0))
        runner.tick(40)
        pill_st = runner.state(vehicle)
        cam_tf = look_at(carla.Location(x=7.0, y=-6.0, z=7.8),
                         carla.Location(x=1.38, y=-9.6, z=6.4))
        results["tests"]["pillar_block"] = {
            "ray_pillar_face_y": round(face.y, 2) if face else None,
            "start": start, "final": pill_st, "min_y": round(y_min, 3),
            "collision_count": len(events),
            "collisions": [e.other_actor.type_id if e.other_actor else None for e in events[:3]],
        }
        results["evidence"].append(runner.capture("07_pillar_block.png", transform=cam_tf))
        blocked = (face is not None and pill_st["y"] > face.y and
                   pill_st["y"] > -11.12 and pill_st["speed_kmh"] < 0.5)
        check(results, "D.pillar_block", blocked,
              "pillar face y=%.2f, vehicle center stopped y=%.2f under throttle 0.75 for 7 s" % (
                  face.y if face else float("nan"), pill_st["y"]))
        vehicle.destroy()

        # ---------- D3: floor exists under every spawn point ----------
        floors = {}
        for i, point in enumerate(runner.spawn_points):
            floors[i] = runner.floor_z(point.location.x, point.location.y,
                                       point.location.z + 0.2)
        deck = {i: z for i, z in floors.items() if abs(z - 5.80) < 0.1}
        results["tests"]["floor_raycasts"] = floors
        check(results, "D.ground_collision",
              len(deck) >= 27,
              "%d/%d spawn points have floor at z=5.80 (ramp spawn excluded)" % (
                  len(deck), len(floors)))

        all_pass = all(c["pass"] for c in results["checks"])
        results["status"] = "PASS" if all_pass else "FAIL"
        print("\nRESULT:", results["status"],
              "(%d/%d checks)" % (sum(c["pass"] for c in results["checks"]),
                                  len(results["checks"])))
        return 0 if all_pass else 1
    finally:
        runner.close()
        with open(os.path.join(out_dir, "result.json"), "w") as fh:
            json.dump(results, fh, indent=2)
        print("wrote", os.path.join(out_dir, "result.json"))


if __name__ == "__main__":
    sys.exit(main())
