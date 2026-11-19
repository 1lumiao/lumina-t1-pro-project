"""Keep a stationary object's final docking pose stable across camera turns."""
import copy
import math
import re

from deepseek_target_track import StationaryTargetTrack


def task_stand_off(goal):
    # Only an explicit target-relative distance; never a push/travel distance.
    matches = re.findall(
        r'(?:正前方|前方|后方|旁边|侧方|距离目标|距目标)\s*(?:约|大约)?\s*'
        r'([0-9]+(?:\.[0-9]+)?)\s*(?:米|m\b)', goal)
    return float(matches[-1]) if matches and float(matches[-1]) > 0 else None


class StationaryObjectDock:
    def __init__(self, relation):
        self.relation = relation
        self.track = StationaryTargetTrack(lock_position=True)
        self.frame = None
        self.goal = None
        self.reanchor_candidate=None
        self.reanchors=0

    def observe(self, measured, decision):
        frame = measured['frame_id']
        if self.frame is not None and frame != self.frame:
            raise ValueError('目标复测坐标系发生变化，未重新生成停靠点')
        association = self.track.update(measured)
        if not association['accepted']:
            point=measured['target_xyz_m']
            eligible=(decision.get('reanchor_target') is True and self.reanchors==0
                and .65 < association['association_distance_m'] <= 1.
                and (association['selected_points'] is None or association['selected_points']>=20))
            stable=bool(eligible and self.reanchor_candidate is not None
                        and math.dist(point,self.reanchor_candidate)<=.15)
            self.reanchor_candidate=list(point) if eligible else None
            association['reanchor_pending']=eligible and not stable
            if not stable:return association
            old=list(self.track.position)
            self.track.position=list(point)
            self.goal=None
            self.reanchors+=1
            association.update(accepted=True,reanchored=True,old_navigation_anchor=old,
                navigation_anchor=list(point),identity_source='DS reference comparison plus two consistent RGB-D measurements')
        else:
            self.reanchor_candidate=None
        self.frame = frame
        if self.goal is None and decision['relation'] == self.relation:
            self.goal = copy.deepcopy(measured)
            # A staging waypoint may see a different surface. Lock the first
            # requested-relation pose, then never move it with later image boxes.
            self.goal.update(relation=self.relation,
                             stand_off_m=decision['stand_off_m'], stage='locked_object_dock')
        return association
