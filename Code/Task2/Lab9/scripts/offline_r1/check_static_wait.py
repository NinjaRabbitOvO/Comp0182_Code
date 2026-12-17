"""Exercise the actual stationary recovery method with controlled sensor loss."""
from types import SimpleNamespace
import time

from align_entry import EntryAlignment


class Fixture:
    def __init__(self, drops):
        self.active=self.goal_handle=None
        self.drops=drops
        self.ticks=self.zeros=0
        self.events=[]
        self.node=self
        self.request=self
        twist=SimpleNamespace(linear=SimpleNamespace(x=0),angular=SimpleNamespace(z=0))
        self.odom={k:(SimpleNamespace(twist=SimpleNamespace(twist=twist)),0) for k in ("A","B")}

    def tick(self):
        time.sleep(.02)
        self.ticks+=1
        if self.ticks<=self.drops: raise RuntimeError("Stale input for tb_lab8_a")

    def log(self,event):
        self.events.append(event)

    def publish(self,msg):
        assert msg.linear.x==0 and msg.angular.z==0

    def zero(self):
        self.zeros+=1


def must_stop(fixture,message):
    try:
        EntryAlignment.static_tick(fixture)
    except RuntimeError as error:
        assert str(error)==message, str(error)
    else:
        raise AssertionError("Expected a protected stop")


if __name__=="__main__":
    short=Fixture(3)
    EntryAlignment.static_tick(short)
    assert short.zeros==3 and short.events==["waiting stopped for fresh sensors","fresh sensors and standstill confirmed"]
    must_stop(Fixture(1000),"Sensors unavailable at stationary alignment")
    active=Fixture(0)
    active.active="A"
    must_stop(active,"Static localisation requested with an active motion lease")
    moving=Fixture(1)
    moving.odom["B"][0].twist.twist.linear.x=.02
    must_stop(moving,"Unexpected motion while waiting for fresh sensors")
    print("PASS: stationary recovery, prolonged loss, active motion lease, unexpected odometry motion")
