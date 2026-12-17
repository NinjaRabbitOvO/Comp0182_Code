"""Independent stopped localisation checks before and after 116's R4 turn."""
import math

from sim_executor import Simulation,main


class FullAlignment(Simulation):
    def send(self,k,row):
        # Each robot gets a fresh pose before the next short segment. This
        # bounds the distance travelled between checks, including the long
        # traverse before R4. Release 35 already has its own stopped scan fit.
        if row["index"]!=35:
            self.aligner.localise_at_rest(k)
            if math.dist(self.pose[k][:2],row["start"])>.038:
                raise RuntimeError("Start mismatch after stationary release check")
        super().send(k,row)


if __name__=="__main__":
    main(FullAlignment)
