#!/usr/bin/env python3
"""pilot.py fwd V T [W] | turn DEG | stop | look | say words... | note text...  (talks to rover_pilot on udp 8112)"""
import json, socket, sys, time
a = sys.argv[1:]; op = a[0] if a else "look"
if op == "note":
    with open("/data/swarm/logs/rover-explore-journal.md", "a") as f: f.write(f"- {time.strftime('%H:%M')} " + " ".join(a[1:]) + "\n")
    print("noted"); sys.exit()
j = {"op": op}
if op == "fwd": j.update(v=float(a[1]), t=float(a[2]), w=float(a[3]) if len(a) > 3 else 0.0)
elif op == "turn": j["deg"] = float(a[1])
elif op == "go": j.update(t=float(a[1]) if len(a) > 1 else 8.0, bias=float(a[2]) if len(a) > 2 else 0.0)
elif op == "say": j["text"] = " ".join(a[1:])
sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sk.settimeout(30)
sk.sendto(json.dumps(j).encode(), ("127.0.0.1", 8112))
print(sk.recvfrom(8192)[0].decode())
