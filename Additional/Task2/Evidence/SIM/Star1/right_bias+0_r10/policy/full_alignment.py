"""Independent stopped localisation checks before and after 116's R4 turn."""
import math

from sim_executor import Simulation,main


class FullAlignment(Simulation):
    def send(self,k,row):
        if k=="A" and row["index"] in (21,25,29,31):
            self.aligner.localise_at_rest("A")
            if math.dist(self.pose[k][:2],row["start"])>.038:
                raise RuntimeError("Start mismatch after stationary R4 approach check")
        super().send(k,row)


if __name__=="__main__":
    main(FullAlignment)
