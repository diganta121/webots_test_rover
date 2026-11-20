from core.config import load_config
from mission.manager import MissionManager

def test_mission_cycles():
    c=load_config();m=MissionManager(c);m.start()
    assert m.waypoint['role']=='START'
    m.on_arrival();assert m.waypoint['role']=='EXCAVATE'
    e=m.on_arrival();assert e['kind']=='EXCAVATE'
    m.on_mechanism_done();assert m.waypoint['role']=='RETURN'
    m.on_arrival();assert m.waypoint['role']=='DUMP'
    m.on_arrival();m.on_mechanism_done()
    assert m.cycle==1 and m.waypoint['role']=='START'
