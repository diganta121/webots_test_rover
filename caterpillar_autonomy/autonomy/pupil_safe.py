"""pupil_apriltags.Detector without its two memory errors (library 1.0.4.post11; both ended the whole program with a bare 'Segmentation fault', 2026-12-25).

1. Destructor: the package frees the tag family first and the detector second, but apriltag_detector_destroy still reads the family (quick_decode_uninit).
   Every detector that goes away can crash: core rebuild (stage / feature / flip), a decimation or thread slider, program exit. Here: detector first.
2. First search with nthreads > 1: the C worker threads are created inside the first detect(). workerpool_add_task grows the task list (realloc) without a
   lock, so a worker that starts while the list is being filled reads freed memory and jumps to a random address. A tracked tag gets a detector of its own
   per decimation, so this can happen in the middle of a run. Here: the first searches are on a picture so small that the list never grows (7 rows of
   work, room for 8); each stage of a search waits for all workers, and once they wait in the pool they only wake when a list is complete."""
import numpy as np
from pupil_apriltags import Detector as _Detector


class Detector(_Detector):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        if int(self.params["nthreads"]) > 1:
            n = max(int(8 * float(self.params["quad_decimate"])), 8)
            tiny = np.full((n, n), 128, np.uint8)
            for _ in range(2):
                self.detect(tiny)

    def __del__(self):
        ptr, self.tag_detector_ptr = getattr(self, "tag_detector_ptr", None), None
        if ptr is None:
            return
        self.libc.apriltag_detector_destroy.restype = None
        self.libc.apriltag_detector_destroy(ptr)
        for name, fam in self.tag_families.items():
            destroy = getattr(self.libc, name + "_destroy")
            destroy.restype = None
            destroy(fam)
        self.tag_families = {}
