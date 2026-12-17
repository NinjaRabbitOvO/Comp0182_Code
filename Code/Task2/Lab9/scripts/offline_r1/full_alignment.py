"""Independent stopped localisation checks before and after 116's R4 turn."""
import math
import time
from geometry_msgs.msg import Twist
from run_once import NAMES,PLAN

from sim_executor import Simulation,main


class FullAlignment(Simulation):
    def __init__(self,out):
        super().__init__(out)
        self.b_request=self.create_publisher(Twist,"/"+NAMES["B"]+"/cmd_vel_nav",1)

    def turn_111_outside_r1(self):
        """Use the checked path for short turn increments at the R1 exit."""
        deadline=time.monotonic()+60
        while time.monotonic()<deadline:
            heading=self.pose["B"][2]
            if abs(math.remainder(heading,2*math.pi))<=math.radians(2):
                return
            self.active="B"
            self.released=time.monotonic()
            try:
                while time.monotonic()<deadline:
                    now=self.pose["B"][2]
                    error=math.remainder(-now,2*math.pi)
                    if abs(error)<=math.radians(1.4) or abs(math.remainder(now-heading,2*math.pi))>=math.radians(24): break
                    cmd=Twist()
                    cmd.angular.z=max(-.17,min(.17,1.6*error))
                    self.b_request.publish(cmd)
                    self.tick(enable=True)
            finally:
                self.b_request.publish(Twist())
                self.aligner.settle()
            self.aligner.localise_at_rest("B")
        raise RuntimeError("R1 exit turn timed out")

    def send(self,k,row):
        # Each robot gets a fresh pose before the next short segment. This
        # bounds the distance travelled between checks, including the long
        # traverse before R4. Release 35 already has its own stopped scan fit.
        if row["index"]!=35:
            self.aligner.localise_at_rest(k)
            if math.dist(self.pose[k][:2],row["start"])>.038:
                raise RuntimeError("Start mismatch after stationary release check")
        if row["index"]==PLAN["exit_turn_release"]:
            self.turn_111_outside_r1()
            if math.dist(self.pose[k][:2],row["start"])>.038:
                raise RuntimeError("Start mismatch after 111 exit turn")
        super().send(k,row)


if __name__=="__main__":
    main(FullAlignment)
