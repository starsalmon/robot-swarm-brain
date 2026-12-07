import json,sys,math
for V in sys.argv[1:]:
    mo=json.load(open(f'out_{V}.json')); drops=open(f'slam_{V}.log').read().count('queue is full')
    # map->base yaw delta vs odom->base yaw delta over 4 s windows
    def w(a): return (a+180)%360-180
    worst=(0,None); j=0
    for i in range(len(mo)):
        while mo[i][0]-mo[j][0]>4: j+=1
        e=abs(w(w(mo[i][1]-mo[j][1])))
        if e>worst[0]: worst=(e,mo[i][0])
    big=sum(1 for i in range(1,len(mo)) if abs(w(mo[i][1]-mo[i-1][1]))>10)
    print(V,'n',len(mo),'queue-full drops',drops,'worst map->odom yaw change in 4s %.1f deg'%worst[0],'at t+%.0fs'%((worst[1] or mo[0][0])-mo[0][0]),'steps>10deg',big,'final map->odom yaw %.1f'%mo[-1][1])
