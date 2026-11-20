"""Small repeatable competition mission state machine; no implicit waypoint skipping."""
class MissionManager:
    def __init__(self,cfg):
        m=cfg['mission']; self.cycles_total=int(m.get('cycles',3)); self.cycle=0; self.waypoint_index=0
        self.waypoints=m.get('cycle_waypoints') or [
            {'tag_id':int(m['start_tag_id']),'role':'START'},
            {'tag_id':int(m['excavation_tag_id']),'role':'EXCAVATE'},
            {'tag_id':int(m['start_tag_id']),'role':'RETURN'},
            {'tag_id':int(m['dump_tag_id']),'role':'DUMP'}]
        self.state='IDLE';self.error=None;self.paused=False
    @property
    def waypoint(self):
        if self.cycle>=self.cycles_total:return None
        return self.waypoints[self.waypoint_index]
    def start(self):
        self.cycle=0;self.waypoint_index=0;self.state='NAVIGATING';self.error=None;self.paused=False
    def on_arrival(self):
        w=self.waypoint
        if w is None:return {'kind':'COMPLETE'}
        role=str(w.get('role','NAV'))
        if role in ('EXCAVATE','DUMP'):
            self.state='MECHANISM';return {'kind':role,'cycle':self.cycle+1,'waypoint':dict(w)}
        self._advance();return {'kind':'ADVANCED','waypoint':self.waypoint}
    def on_mechanism_done(self):self._advance()
    def on_mechanism_error(self,reason):self.state='FAULT';self.error=str(reason)
    def _advance(self):
        self.waypoint_index+=1
        if self.waypoint_index>=len(self.waypoints):
            self.cycle+=1;self.waypoint_index=0
        if self.cycle>=self.cycles_total:self.state='COMPLETE'
        else:self.state='NAVIGATING'
    def pause(self):self.paused=True;self.state='PAUSED'
    def resume(self):
        if self.state=='PAUSED':self.paused=False;self.state='NAVIGATING'
    def status(self):
        return {'state':self.state,'cycle':self.cycle+1 if self.cycle<self.cycles_total else self.cycle,
                'cycles_total':self.cycles_total,'waypoint_index':self.waypoint_index,'waypoint':self.waypoint,'error':self.error}
