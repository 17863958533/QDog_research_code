#!/usr/bin/env python3
"""GeoNav3D V3 geometric comparison with development/frozen holdout separation.

Python 3.8+.  python v3_planner.py develop OUTPUT
              python v3_planner.py holdout OUTPUT --freeze OUTPUT/frozen_protocol.json
"""
import argparse
from collections import defaultdict
import csv
from dataclasses import dataclass
import hashlib
import heapq
from itertools import product
import json
import math
from pathlib import Path
from statistics import mean
import time

from v6_geometry import endpoint_pairs, geometry

CELL=.20
SCENES=("Ramp","Stairs","Corridor","Obstacles","Stacked","No-entry")
METHODS=("Distance A*","Widest-shortest","V2 risk/minimum","Layer only","Rim only","V3 full")
ZRISK=1.5
RISK_RADIUS=.80
BOUNDARY_CAP=1.60
RIM_TARGET=.56
RIM_BETA_CANDIDATES=(0.,.75,1.5,3.,6.)
MAX_DEV_STRETCH=1.25
OFFSETS=tuple((i,j,k,math.sqrt(i*i+j*j+k*k)*CELL) for i,j,k in product((-1,0,1),repeat=3) if (i,j,k)!=(0,0,0))
NEAR_XY=sorted((math.hypot(max(abs(i)-.5,0),max(abs(j)-.5,0))*CELL,i,j)
               for i,j in product(range(-8,9),repeat=2) if (i,j)!=(0,0))

def hash_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def write_json(path, payload):
    path.write_text(json.dumps(payload,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")

def write_csv(path,rows,columns=None):
    if isinstance(rows,list) and not rows and not columns:
        raise ValueError("Need columns for an empty table")
    names=columns if columns is not None else list(rows[0])
    with path.open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=names,extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)

def xyz(cell):
    return tuple(round(q*CELL,10) for q in cell)

def ramp_profile(x,left,right,top):
    return top*min(1.,max(0.,(x-left)/(right-left)))

def round_node(v):
    return int(math.floor(v+.5))

@dataclass
class Fixture:
    name: str
    support: set
    forbidden: set
    graph: dict
    lowest: dict
    edge: dict
    obstacle: dict
    risk: dict

def local_support(heights,pz,max_delta=1):
    return any(abs(pz-z)<=max_delta for z in heights)

def build(scene):
    support,forbidden=geometry(scene)
    allowed=support-forbidden
    cols=defaultdict(set)
    legal=defaultdict(set)
    for x,y,z in support:
        cols[x,y].add(z)
    for x,y,z in allowed:
        legal[x,y].add(z)
    lowest={k:min(v) for k,v in legal.items()}
    graph={}
    edge={}
    obstacle={}
    risk={}
    for x,y,z in sorted(allowed):
        p=x,y,z
        ns=[]
        for i,j,k,length in OFFSETS:
            q=x+i,y+j,z+k
            if (i==0 and j==0) or q not in allowed:
                continue
            if i and j:
                if not (local_support(legal.get((x+i,y),()),z,0) or
                        local_support(legal.get((x+i,y),()),z+k,0)):
                    continue
                if not (local_support(legal.get((x,y+j),()),z,0) or
                        local_support(legal.get((x,y+j),()),z+k,0)):
                    continue
            ns.append((q,length))
        graph[p]=tuple(ns)
        margin=BOUNDARY_CAP
        for clear,i,j in NEAR_XY:
            if clear>=BOUNDARY_CAP:
                break
            # One voxel permits adjacent quantization and a 0.2 m stair.
            # Remote search columns do not bridge distinct support levels.
            if not local_support(cols.get((x+i,y+j),()),z,1+int(.32*math.hypot(i,j))):
                margin=clear
                break
        edge[p]=margin
        near=min((math.dist(p,b)*CELL for b in forbidden),default=BOUNDARY_CAP)
        obstacle[p]=min(near,BOUNDARY_CAP)
        risk[p]=(RISK_RADIUS+CELL-near)/(RISK_RADIUS+CELL) if near<=RISK_RADIUS else 0.
    for p,neighbors in graph.items():
        assert all(p in dict(graph[n]) for n,_ in neighbors),f"asymmetry at {scene}/{p}"
    return Fixture(scene,support,forbidden,graph,lowest,edge,obstacle,risk)

def cases(f,stage):
    endpoints=endpoint_pairs(f.name,stage)
    if f.name=="Stacked":
        base=endpoints
    else:
        base=[tuple((x,y,f.lowest[x,y]) for x,y in pair) for pair in endpoints]
    for k,(start,goal) in enumerate(base,1):
        assert start in f.graph and goal in f.graph and start!=goal
        for node in (start,goal):
            assert f.edge[node]>=.29,(f.name,stage,k,node,f.edge[node])
        yield f"{'D' if stage=='development' else 'H'}{k:02d}",start,goal

def rim(f,n):
    return max(0.,(RIM_TARGET-f.edge[n])/RIM_TARGET)**2

def search(f,start,goal,risk_weight=0.,rim_weight=0.,restriction=None,dijkstra=False):
    if restriction is not None and (start not in restriction or goal not in restriction):
        return [],0
    dist={start:0.}
    parent={}
    distance=lambda p:math.dist(p,goal)*CELL if not dijkstra else 0.
    queue=[(distance(start),0.,start)]
    expansions=0
    while queue:
        _,g,n=heapq.heappop(queue)
        if g>dist[n]+1.e-12:
            continue
        expansions+=1
        if n==goal:
            route=[goal]
            while route[-1]!=start:
                route.append(parent[route[-1]])
            return route[::-1],expansions
        for nxt,meter in f.graph[n]:
            if restriction is not None and nxt not in restriction:
                continue
            alt=g+meter+CELL*(risk_weight*f.risk[nxt]+rim_weight*rim(f,nxt))
            if alt+1.e-12>=dist.get(nxt,math.inf):
                continue
            dist[nxt]=alt
            parent[nxt]=n
            heapq.heappush(queue,(alt+distance(nxt),alt,nxt))
    return [],expansions

def widest_shortest(f,start,goal):
    available={k:min(f.edge[k],f.obstacle[k]) for k in f.graph}
    best={start:available[start]}
    queue=[(-best[start],start)]
    expansions=0
    while queue:
        neg,n=heapq.heappop(queue)
        actual=-neg
        if actual<best[n]-1.e-12:
            continue
        expansions+=1
        if n==goal:
            threshold=best[goal]
            candidates={n for n,value in available.items() if value+1.e-12>=threshold}
            route,local=search(f,start,goal,restriction=candidates,dijkstra=True)
            return route,expansions+local
        for v,_ in f.graph[n]:
            m=min(actual,available[v])
            if m<=best.get(v,-1.)+1.e-12:
                continue
            best[v]=m
            heapq.heappush(queue,(-m,v))
    return [],expansions

def publish(f,path,preserve):
    return path[:] if preserve else [(x,y,f.lowest[x,y]) for x,y,z in path]

def measures(f,p,ref,goal):
    if not p:
        return dict(found=0, length_m=None, reference_length_m=None, min_rim_clearance_m=None,
                    min_B_center_distance_capped_m=None, near_rim_vertices=None,
                    Rb_exposure=None, rim_exposure=None, changed_layer_vertices=None,
                    reference_broken_edges=None, reference_duplicate_vertices=None,
                    reference_goal_vertical_error_m=None, reference_valid=0)
    assert all(v in f.graph for v in ref)
    def length(a):
        return sum(math.dist(x,y)*CELL for x,y in zip(a,a[1:]))
    return dict(found=1,length_m=length(p),reference_length_m=length(ref),
                min_rim_clearance_m=min(f.edge[n] for n in p),
                min_B_center_distance_capped_m=min(f.obstacle[n] for n in p),
                near_rim_vertices=sum(f.edge[n]+1.e-9<RIM_TARGET for n in p),
                Rb_exposure=sum(f.risk[n] for n in p[1:]),rim_exposure=sum(rim(f,n) for n in p[1:]),
                changed_layer_vertices=sum(a[2]!=b[2] for a,b in zip(p,ref)),
                reference_broken_edges=sum(a!=b and b not in dict(f.graph[a]) for a,b in zip(ref,ref[1:])),
                reference_duplicate_vertices=sum(a==b for a,b in zip(ref,ref[1:])),
                reference_goal_vertical_error_m=(ref[-1][2]-goal[2])*CELL,
                reference_valid=int(ref[0]==p[0] and ref[-1]==goal and all(
                    a==b or b in dict(f.graph[a]) for a,b in zip(ref,ref[1:]))))

def execution_case(f,stage,query,start,goal,method,beta):
    before=time.perf_counter_ns()
    if method=="Widest-shortest":
        path,pops=widest_shortest(f,start,goal)
    else:
        path,pops=search(f,start,goal,0. if method=="Distance A*" else ZRISK,
                         beta if method in ("Rim only","V3 full") else 0.)
    search_ms=(time.perf_counter_ns()-before)/1.e6
    preserve=method not in ("V2 risk/minimum","Rim only")
    ref=publish(f,path,preserve)
    row=dict(stage=stage,scene=f.name,query=query,method=method,sx=start[0],sy=start[1],
             sz=start[2],gx=goal[0],gy=goal[1],gz=goal[2],pops=pops,search_ms=search_ms,
             rim_beta=beta if method in ("Rim only","V3 full") else 0.,
             publication="selected layer" if preserve else "column minimum")
    row.update(measures(f,path,ref,goal))
    return row,path,ref


def write_common(fixtures,out):
    doc=[]
    cells=[]
    queries=[]
    for f in fixtures:
        scoped_queries=[]
        for stage in ("development","holdout"):
            for case,a,b in cases(f,stage):
                scoped_queries.append(dict(split=stage,id=case,start=a,goal=b))
                queries.append(dict(stage=stage,scene=f.name,query=case,sx=a[0],sy=a[1],sz=a[2],
                                    gx=b[0],gy=b[1],gz=b[2],
                                    floor_direction="up" if b[2]>a[2] else "down" if b[2]<a[2] else "same"))
        doc.append(dict(name=f.name,resolution_m=CELL,traversable=sorted(f.graph),hard=sorted(f.forbidden),
                        support=sorted(f.support),queries=scoped_queries))
        for x,y,z in sorted(f.support):
            p=x,y,z
            cells.append(dict(scene=f.name,x_cell=x,y_cell=y,z_cell=z,hard_B=int(p in f.forbidden),
                              rim_clearance_m=f.edge.get(p),obstacle_center_clearance_m=f.obstacle.get(p),
                              C_pre=f.risk.get(p)))
    write_json(out/"shared_graph.json",{"schema":"geo_v3_graph_1","scenes":doc})
    write_csv(out/"scene_cells.csv",cells)
    write_csv(out/"queries.csv",queries)

def dataset(fixtures,stage,beta,folder):
    rows=[]
    paths=[]
    for f in fixtures:
        for q,a,b in cases(f,stage):
            for method in METHODS:
                row,published_graph,reference=execution_case(f,stage,q,a,b,method,beta)
                rows.append(row)
                for component,path in (("searched",published_graph),("published",reference)):
                    for i,(x,y,z) in enumerate(path):
                        paths.append(dict(stage=stage,scene=f.name,query=q,method=method,component=component,
                                          vertex=i,x_cell=x,y_cell=y,z_cell=z))
    write_csv(folder/f"{stage}_runs.csv",rows)
    write_csv(folder/f"{stage}_paths.csv",paths)
    stats=[]
    for scene in (*SCENES,"All"):
        for method in METHODS:
            included=[r for r in rows if r["method"]==method and (scene=="All" or r["scene"]==scene)]
            found=[r for r in included if r["found"]]
            row=dict(stage=stage,scene=scene,method=method,queries=len(included),
                     found=len(found),reference_valid=sum(r["reference_valid"] for r in included))
            for k in ("length_m","min_rim_clearance_m","min_B_center_distance_capped_m","near_rim_vertices",
                      "Rb_exposure","rim_exposure","changed_layer_vertices","reference_broken_edges",
                      "reference_goal_vertical_error_m","pops"):
                row[f"mean_{k}"]=mean(r[k] for r in found) if found else None
            stats.append(row)
    write_csv(folder/f"{stage}_summary.csv",stats)
    return rows

def parameter_freeze(fixtures,out):
    from datetime import datetime,timezone
    data=[]
    for f in fixtures:
        for q,a,b in cases(f,"development"):
            path,_=search(f,a,b,ZRISK)
            baseline=measures(f,path,path,b)["length_m"]
            for beta in RIM_BETA_CANDIDATES:
                m,_,_=execution_case(f,"development",q,a,b,"V3 full",beta)
                row=dict(scene=f.name,query=q,beta=beta,baseline_length_m=baseline,
                         length=m["length_m"],stretch=m["length_m"]/baseline,
                         near_rim_vertices=m["near_rim_vertices"],rim_exposure=m["rim_exposure"],
                         min_rim_clearance_m=m["min_rim_clearance_m"])
                data.append(row)
    sums=[]
    for beta in RIM_BETA_CANDIDATES:
        group=[r for r in data if r["beta"]==beta]
        sums.append(dict(beta=beta,mean_rim_exposure=mean(r["rim_exposure"] for r in group),
                         mean_stretch=mean(r["stretch"] for r in group),
                         max_stretch=max(r["stretch"] for r in group),
                         mean_near_rim_vertices=mean(r["near_rim_vertices"] for r in group),
                         passes_stretch_constraint=max(r["stretch"] for r in group)<=MAX_DEV_STRETCH))
    best=min((r for r in sums if r["passes_stretch_constraint"]),
             key=lambda a:(a["mean_rim_exposure"],a["mean_stretch"],a["beta"]))
    write_csv(out/"development_candidates.csv",data)
    write_csv(out/"development_candidates_summary.csv",sums)
    payload={"frozen_utc":datetime.now(timezone.utc).isoformat(),"selection_stage":"development endpoints only",
             "selected_rim_beta":best["beta"],"boundary_risk_weight":ZRISK,"rim_target_m":RIM_TARGET,
             "resolution_m":CELL,"max_per_development_query_path_stretch":MAX_DEV_STRETCH,
             "selection_order":["minimum average rim exposure","minimum mean length ratio","minimum beta"],
             "planner_sha256":hash_file(__file__),"common_graph_sha256":hash_file(out/"shared_graph.json"),
             "selected_development_summary":best,"holdout_definition":"different endpoints and directions on the same fixed geometry",
             "physical_selection_predeclared":{"scenes":SCENES,"query_ids":["H01","H03"],
                "methods":["Distance A*","V2 risk/minimum","Layer only","Rim only","V3 full","Widest-shortest"],
                "smoke":{"scene":"No-entry","query":"H01","method":"V3 full"},"no_post_hoc_replacement":True}}
    write_json(out/"frozen_protocol.json",payload)
    return payload

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("stage",choices=("inputs","develop","holdout"))
    p.add_argument("output",type=Path)
    p.add_argument("--freeze",type=Path)
    args=p.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    fixtures=[build(scene) for scene in SCENES]
    write_common(fixtures,args.output)
    if args.stage=="inputs":
        return
    if args.stage=="develop":
        fixed=parameter_freeze(fixtures,args.output)
        dataset(fixtures,"development",fixed["selected_rim_beta"],args.output)
    else:
        if not args.freeze:
            p.error("Holdout requires the protocol frozen after the development-only sweep.")
        fixed=json.loads(args.freeze.read_text(encoding="utf-8"))
        assert hash_file(__file__)==fixed["planner_sha256"],"Planner changed after freeze"
        assert hash_file(args.output/"shared_graph.json")==fixed["common_graph_sha256"],"Graph changed after freeze"
        dataset(fixtures,"holdout",fixed["selected_rim_beta"],args.output)
    print(args.stage,"beta",fixed["selected_rim_beta"])

if __name__=="__main__":
    main()


