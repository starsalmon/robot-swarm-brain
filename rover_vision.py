#!/usr/bin/env python3
"""Rover local vision (Cain 2026-11-30): a small VLM on the NUC GPU (Ollama, 127.0.0.1:11434) turns the AI cam frame
into a short text label every few seconds while Rover explores. Text only, nothing leaves the house.

  in   /rover/camera/image_raw/compressed (JPEG), /rover/behaviour/status (runs only while EXPLORE + Go, local mode)
  out  /rover/vision/label  String JSON {t, model, ms, caption, room, objects, under_furniture, door}
       /rover/speech/say    occasional callouts: a new room ("I found the kitchen"), a find (door, person, pet, toy)
       /logs/rover-explore-journal.md  a line per callout / new room, with the frame saved under SNAP_DIR
  rover_local_explore.py uses under_furniture to stop short of the gap under beds and tables that the lidar sees
  straight through.

Env: VISION_MODEL (gemma3:4b), VISION_S (min seconds between frames, 3), VISION_ALWAYS=1 (run even when not
exploring: dry runs), VISION_SPEAK=0 (no callouts), OLLAMA_URL.
Bench: python3 rover_vision.py --bench a.jpg b.jpg ...   (no ROS needed)
"""
import base64, json, os, random, sys, time, urllib.request

E = lambda k, d: type(d)(os.environ.get(k, d))
MODEL = E("VISION_MODEL", "gemma3:4b")
URL = E("OLLAMA_URL", "http://127.0.0.1:11434")
PERIOD = E("VISION_S", 3.0)
ALWAYS = E("VISION_ALWAYS", 0) >= 1
SPEAK = E("VISION_SPEAK", 1) >= 1
JOURNAL = E("JOURNAL", "/logs/rover-explore-journal.md")
SNAP_DIR = E("SNAP_DIR", "/captures/explore-" + time.strftime("%Y%m%d"))
CALL_GAP_S = E("VISION_CALL_GAP_S", 25.0)       # at most one callout this often
ROOM_REPEAT_S = E("VISION_ROOM_REPEAT_S", 300.0)  # do not re-announce the same room within this
ROOMS = ["kitchen", "living room", "dining room", "bedroom", "kids bedroom", "bathroom", "toilet", "laundry", "hallway",
         "entry", "study", "garage", "outdoors", "unknown"]
FINDS = {"door": "a door", "open door": "an open door", "person": "someone", "dog": "a dog", "cat": "a cat",
         "toy": "a toy", "ball": "a ball", "stairs": "some stairs", "shoes": "some shoes", "plant": "a plant",
         "fridge": "the fridge", "bed": "a bed", "couch": "the couch", "sofa": "the couch", "television": "the TV", "tv": "the TV"}
SCHEMA = {"type": "object", "properties": {
    "caption": {"type": "string"},
    "room": {"type": "string", "enum": ROOMS},
    "objects": {"type": "array", "items": {"type": "string"}},
    "under_furniture": {"type": "boolean"},
    "door": {"type": "boolean"}},
    "required": ["caption", "room", "objects", "under_furniture", "door"]}
PROMPT = ("You are the eyes of a small floor robot (camera 15 cm above the floor) exploring a family home. "
          "Describe this camera frame. caption: one short sentence, at most 14 words, of what is ahead. "
          "room: which room of a house this is (a desk or office chair means the study). objects: up to 4 notable objects, one or two words each. "
          "under_furniture: true only if the camera is looking into the dark low gap under a bed, couch, table or "
          "cabinet, with its underside or slats close above. door: true if a doorway or door is clearly visible. "
          "Answer with JSON only.")


def ask(jpeg, model=MODEL, timeout=30.0):
    body = dict(model=model, stream=False, format=SCHEMA, keep_alive=E("VISION_KEEP_ALIVE", "10m"),
                options=dict(temperature=0.1, num_predict=120, num_ctx=2048),
                messages=[dict(role="user", content=PROMPT, images=[base64.b64encode(jpeg).decode()])])
    t0 = time.time()
    rq = urllib.request.Request(URL + "/api/chat", data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(rq, timeout=timeout) as r:
        out = json.loads(r.read())
    ms = int((time.time() - t0) * 1000)
    txt = out.get("message", {}).get("content", "")
    try:
        d = json.loads(txt)
    except ValueError:
        d = dict(caption=txt.strip()[:120], room="unknown", objects=[], under_furniture=False, door=False)
    d["caption"] = str(d.get("caption", ""))[:140]
    d["room"] = d.get("room") if d.get("room") in ROOMS else "unknown"
    d["objects"] = [str(o)[:30].lower() for o in (d.get("objects") or [])][:4]
    d["under_furniture"] = bool(d.get("under_furniture")); d["door"] = bool(d.get("door"))
    d.update(t=time.time(), model=model, ms=ms)
    return d


def bench(paths):
    for m in [x for x in os.environ.get("BENCH_MODELS", MODEL).split(",") if x]:
        try: ask(open(paths[0], "rb").read(), m, 120)      # warm-up / load
        except Exception as e: print(m, "load failed:", e); continue
        for p in paths:
            d = ask(open(p, "rb").read(), m, 60)
            print(json.dumps(dict(model=m, file=os.path.basename(p), ms=d["ms"], caption=d["caption"], room=d["room"],
                                  objects=d["objects"], under=d["under_furniture"], door=d["door"])), flush=True)


def main():
    import threading
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    class V(Node):
        def __init__(s):
            super().__init__("rover_vision")
            s.img = None; s.t_img = 0.0; s.st = {}; s.t_st = 0.0
            s.rooms = []; s.room_said = {}; s.obj_said = {}; s.t_call = 0.0; s.t_note = 0.0; s.last_room = None
            s.create_subscription(CompressedImage, "/rover/camera/image_raw/compressed", s.on_img, qos_profile_sensor_data)
            s.create_subscription(String, "/rover/behaviour/status", s.on_st, 10)
            s.pub = s.create_publisher(String, "/rover/vision/label", 10)
            s.psay = s.create_publisher(String, "/rover/speech/say", 10)
            os.makedirs(SNAP_DIR, exist_ok=True)
            threading.Thread(target=s.loop, daemon=True).start()
            s.get_logger().info(f"rover_vision up: {MODEL} at {URL}, every {PERIOD}s while exploring (always={ALWAYS})")

        def on_img(s, m): s.img = bytes(m.data); s.t_img = time.time()

        def on_st(s, m):
            try: s.st = json.loads(m.data); s.t_st = time.time()
            except ValueError: pass

        def active(s):
            if ALWAYS: return True
            st = s.st
            return time.time() - s.t_st < 3 and st.get("state") == "EXPLORE" and st.get("go") and st.get("allow") and st.get("explore_mode") == "local"

        def say(s, text):
            if not SPEAK or not s.active() or ALWAYS and not s.st.get("go"): 
                s.get_logger().info(f"(would say) {text}"); return
            m = String(); m.data = text; s.psay.publish(m); s.get_logger().info(f"say: {text}")

        def note(s, text, jpeg):
            fn = os.path.join(SNAP_DIR, time.strftime("%H%M%S") + ".jpg")
            try:
                with open(fn, "wb") as f: f.write(jpeg)
                with open(JOURNAL, "a") as f: f.write(f"- {time.strftime('%H:%M')} local explore: {text} Snapshot {fn}.\n")
            except OSError as e:
                s.get_logger().warning(f"journal: {e}")

        def loop(s):
            while rclpy.ok():
                t0 = time.time()
                if s.active() and s.img is not None and t0 - s.t_img < 1.5:
                    jpeg = s.img
                    try:
                        d = ask(jpeg)
                    except Exception as e:
                        s.get_logger().warning(f"vlm failed: {e}"); time.sleep(5); continue
                    d["t"] = t0                                  # capture time, not answer time
                    m = String(); m.data = json.dumps(d); s.pub.publish(m)
                    s.get_logger().info(f"{d['ms']} ms [{d['room']}] {d['caption']} objs={d['objects']} under={d['under_furniture']} door={d['door']}")
                    s.react(d, jpeg)
                time.sleep(max(0.2, PERIOD - (time.time() - t0)))

        def react(s, d, jpeg):
            now = time.time(); room = d["room"]
            s.rooms = (s.rooms + [room])[-3:]
            msg = None
            if room != "unknown" and s.rooms[-2:] == [room, room] and room != s.last_room:
                s.last_room = room
                if now - s.room_said.get(room, 0) > ROOM_REPEAT_S:
                    s.room_said[room] = now
                    msg = random.choice([f"I found the {room}!", f"This looks like the {room}.", f"Now exploring the {room}."])
                s.note(f"now in the {room}: {d['caption']}", jpeg)
            if msg is None and now - s.t_call > CALL_GAP_S:
                for o in d["objects"] + (["door"] if d["door"] else []):
                    key = next((k for k in FINDS if k in o), None)
                    if key and now - s.obj_said.get(key, 0) > 180:
                        s.obj_said[key] = now; msg = random.choice([f"I see {FINDS[key]}.", f"Ooh, {FINDS[key]}!"])
                        s.note(f"FIND: {d['caption']}", jpeg); break
            if d["under_furniture"]:
                s.note(f"under furniture ahead, turning away: {d['caption']}", jpeg)
            if msg and now - s.t_call > CALL_GAP_S:
                s.t_call = now; s.say(msg)
            elif now - s.t_note > 120:
                s.t_note = now; s.note(d["caption"], jpeg)

    from rclpy.executors import ExternalShutdownException
    rclpy.init(); n = V()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally: n.destroy_node(); rclpy.try_shutdown()


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--bench": bench(sys.argv[2:])
    else: main()
