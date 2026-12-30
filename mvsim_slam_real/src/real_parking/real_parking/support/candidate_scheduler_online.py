"""Optional E integration: immutable same candidate snapshots, persistent search jobs.
Original latest RAW precheck and READY/execution guards still perform acceptance.
"""
import json,time,numpy as np
from pathlib import Path

def install(cls):
 original=cls.submit_plan_candidates
 def submit(self):
  context=self.plan_context
  if context['survey']:return original(self)
  def work():
   import tractor_trailer_hybrid_astar as mod
   from resumable import schedule
   if getattr(mod,'_steering_priority',False):
    from priority_schedule import schedule
   queue=[];grids={}
   normal=context['normal'];road=self.staging_road_coordinate(normal)
   for i,(grid,goal,shift,lateral) in enumerate(context['attempts']):
    distances=self.staging_distances(grid,goal,normal)
    if not distances:continue
    key=str(id(grid));grids[key]=grid;item={'index':i,'map_variant':key,'goal':goal.tolist(),'shift':shift,'lateral':lateral}
    item['staging_distances']=distances
    queue.append(item)
   if not queue:raise RuntimeError('no observed-safe staging pose for any goal candidate')
   out=Path(self.get_parameter('blocked_debug_directory').value);beg=time.monotonic()
   while True:
    winner,jobs,events=schedule(mod,context['start'],queue,grids,self.geometry,self.footprints,normal,road,timeout=context['timeout'],existing_jobs=context.get('resume_jobs'))
    context['resume_jobs']=jobs
    if getattr(mod,'_steering_priority',False):
     # Hard-filter every available candidate on the same latest RAW grid, then rank.
     import tractor_parallel_parking_auto as auto
     raw_grid=self.grid(False);ranker=mod.HybridAStar(self.geometry,self.footprints,raw_grid,timeout=context['timeout']);valid=[]
     for job in jobs:
      if job['status']!='FOUND':continue
      metrics=auto.path_metrics(raw_grid,job['path'].states,self.footprints)
      if not metrics['valid']:job['status']='REJECTED';continue
      job['priority_key']=ranker.priority_rank(job['path'])
      if getattr(self,'field_auto',False):
       try:
        tracked,margin,final=self.preview_candidate(job['path'],np.asarray(job['item']['goal']),raw_grid)
       except RuntimeError as exc:
        job['status']='REJECTED'
        reason=f"field preview {job['item']['index']}: {exc}"
        context['failures'].append(reason)
        self.get_logger().info(reason)
        events.append(dict(index=job['item']['index'],status='REJECTED',reason=reason))
        continue
       job['tracked']=tracked
       job['priority_key']=(-min(margin,auto.PLANNER_PREFERRED_CLEARANCE_M),*job['priority_key'])
       events.append(dict(index=job['item']['index'],status='PREVIEW_OK',
                          minimum_m=margin,final=final.tolist()))
      valid.append(job)
     winner=min(valid,key=lambda j:j['priority_key']) if valid else None
     with (out/'steering_priority_candidates.jsonl').open('a') as f:
      f.write(json.dumps({'elapsed_s':time.monotonic()-beg,'hard_RAW_filtered':True,'available':[{'index':j['item']['index'],'goal':j['item']['goal'],'rank':j['priority_key'],'expanded':j['expanded']} for j in valid],'chosen':winner['item']['index'] if winner else None})+'\n')
     if winner is None and any(j['status'] not in ['FAILED','REJECTED','SELECTED'] for j in jobs):continue
    with (out/'candidate_scheduler.jsonl').open('a') as f:
     f.write(json.dumps({'event':'schedule_end','monotonic_s':time.monotonic(),'elapsed_s':time.monotonic()-beg,'events':events,'winner':winner['item'] if winner else None})+'\n')
    if winner is None:raise RuntimeError('candidate search exhausted with preserved resumable search states')
    idx=winner['item']['index'];grid,candidate,shift,lateral=context['attempts'][idx];context['next_index']=idx+1;path=winner['path']
    # The original RAW precheck is retained exactly before a path can be returned.
    import tractor_parallel_parking_auto as auto
    raw=auto.path_metrics(self.grid(False),path.states,self.footprints)
    if not raw['valid']:
     winner['status']='REJECTED';context['failures'].append(f'goal shift={shift:.2f}, lateral={lateral:.2f}: latest RAW candidate precheck rejected');continue
    if 'tracked' in winner:
     # Consume once so a later READY rejection cannot retry the same candidate.
     winner['status']='SELECTED'
     path=context['previewed_path']=winner['tracked']
    return path,grid,grid is context['filled'],candidate,shift,lateral
  self.future=self.planner_pool.submit(work)
 cls.submit_plan_candidates=submit
