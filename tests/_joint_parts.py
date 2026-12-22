"""two linked parts for test_assembly_joints (top level: the assembly builds parts in processes of their own)"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))


def build_part(job):
    import scdesign
    group, out_path, log = job
    d = scdesign.Design(target=out_path, log=log)
    if group == "a":
        d.box_corner("a", (40, 20, 10), (0, -10, 0))
    else:
        d.box_corner("b", (40, 10, 10), (40, -5, 0))    # (b beside a: the hinge at x 40)
    d.save(out_path)
    n = list(d.notes)
    d.close()
    return n


def build_pair(job):
    """two fingers on a base for the gear-coupling test"""
    import scdesign
    group, out_path, log = job
    d = scdesign.Design(target=out_path, log=log)
    if group == "base":
        d.box_corner("base", (60, 20, 5), (-30, -10, -5))
    elif group == "fl":
        d.box_corner("fl", (6, 30, 5), (-23, 0, 0))     # (a finger along +y from its pivot at x -20)
    else:
        d.box_corner("fr", (6, 30, 5), (17, 0, 0))
    d.save(out_path)
    n = list(d.notes)
    d.close()
    return n
