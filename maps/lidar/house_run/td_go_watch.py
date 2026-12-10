import rclpy, time, re, math, os, sys
from std_msgs.msg import String
from nav_msgs.msg import Odometry
rclpy.init(); n=rclpy.create_node("td_go_watch")
st={"d":None,"o":None}
n.create_subscription(String,"/rover/drive_diag",lambda m: st.__setitem__("d",m.data),10)
n.create_subscription(Odometry,"/odom",lambda m: st.__setitem__("o",(m.pose.pose.position.x,m.pose.pose.position.y)),10)
H="/maps/lidar/house_run"; log=open("/maps/lidar/house_run/td_go_watch.log","a")
def g(k):
    m=re.search(r"\b"+k+r"=([^ ]+)",st["d"] or ""); return m.group(1) if m else None
def P(s):
    s=time.strftime("%H:%M:%S")+" "+s; print(s,flush=True); log.write(s+"\n"); log.flush()
t0=time.time(); go_t=None; base=None; verdict=None; lastp=0
while time.time()-t0<200:
    rclpy.spin_once(n,timeout_sec=0.1)
    if not st["d"]: continue
    ses=g("ses"); tl=int(g("ticksL") or 0); tr=int(g("ticksR") or 0); dr=int(g("drop") or 0); cm=int(g("cmds") or 0)
    if time.time()-lastp>1:
        lastp=time.time(); P(f"ses={ses} ticks={tl}/{tr} cmds={cm} drop={dr} tgt={g('tgt')} cur={g('cur')} odom={st['o']}")
    if go_t is None and ses=="1":
        go_t=time.time(); base=(tl,tr,dr,st["o"]); P("GO seen (ses=1)")
    if go_t:
        el=time.time()-go_t
        moved=(tl-base[0])+(tr-base[1])
        if moved>20 and el>=3:
            od=st["o"]; dist=math.hypot(od[0]-base[3][0],od[1]-base[3][1]) if od and base[3] else None
            if el>=8:
                verdict=f"DRIVING ticks+{tl-base[0]}/{tr-base[1]} drop+{dr-base[2]} odom_moved={dist}"; break
        elif el>=5.5 and moved<=20:
            verdict=f"NOMOTION ticks+{tl-base[0]}/{tr-base[1]} drop+{dr-base[2]}"
            open(H+"/stop.flag","w").write("no wheel motion within 5s of Go\n"); open(H+"/babysit.quit","w").write("stop\n"); break
P("VERDICT "+str(verdict))
