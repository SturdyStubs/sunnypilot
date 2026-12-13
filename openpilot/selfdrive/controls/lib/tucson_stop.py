import math
import statistics
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from openpilot.selfdrive.controls.radard import Track, KalmanParams, DT_MDL, V_EGO_STATIONARY, get_custom_yrel

def stopped_tucson_track(CP, CP_SP, rr, vision, lead, v_ego):
    if CP.carFingerprint != 'HYUNDAI_TUCSON_4TH_GEN' or not CP.openpilotLongitudinalControl or (not CP_SP.flags & HyundaiFlagsSP.RADAR_FULL_RADAR) or (not rr.radarTracksAvailable) or (not lead.present) or lead.radar or (not (vision.prob >= 0.9 and 0 <= v_ego < V_EGO_STATIONARY and (1 < lead.dRel < 15) and (abs(lead.vLead) < 1))):
        return None
    candidates = [p for p in rr.points if p.motionState == 3 and p.sourceBus == 1 and (528 <= p.sourceAddress <= 543) and (p.trackAge >= 3) and (1 < p.dRel < 15) and (abs(p.dRel - lead.dRel) < 1.0) and (abs(p.yRel) < 1) and (abs(p.yRel - lead.yRel) < 1) and (abs(p.vRel + v_ego) < 0.5)]
    return candidates[0] if len(candidates) == 1 else None
'Offline-only continuity test for a previously confirmed lead. Never initializes a stop.'

def continued_stop(sm, previous, confirmations, reference, target, active, missing):
    if previous is None or confirmations < 3 or missing or (not active) or (not sm.get('safe_sample')) or (not target < 0):
        return False
    cs = sm['carState']
    if not (cs.canValid and 0 <= cs.vEgo < 0.2 and (abs(cs.steeringAngleDeg) < 15)) or cs.brakePressed or cs.gasPressed:
        return False
    radar = sm['radarTracks']
    lead = sm['radarState'].leadOne
    if not radar.radarTracksAvailable or any(radar.errors.to_dict().values()) or (not lead.present):
        return False
    if not (abs(lead.vLead) < 0.15 and 1 < lead.dRel < 6 and (abs(lead.yRel) < 1)):
        return False
    cameras = sm['modelV2'].leadsV3
    if not cameras or not all((cameras[0].x, cameras[0].y, cameras[0].v)):
        return False
    c = cameras[0]
    if not (c.prob >= 0.95 and abs(c.v[0]) < 0.15 and (abs(c.y[0]) < 1)):
        return False
    near = [p for p in radar.points if 0 < p.dRel < 7 and abs(p.yRel) < 1]
    if len(near) != 1:
        return False
    p = near[0]
    return p.trackId == previous and p.motionState == 3 and (p.sourceBus == 1) and (528 <= p.sourceAddress <= 543) and (p.trackAge >= 3) and (1 < p.dRel < 6) and (abs(p.dRel - reference) < 0.45) and (abs(p.dRel - lead.dRel) < 1) and (abs(p.dRel - (c.x[0] - 1.52)) < 1) and (abs(p.yRel + c.y[0]) < 1) and (abs(p.vRel + cs.vEgo) < 0.15)

class ObservationCheck:

    def __init__(self):
        self.prev = {}
        self.time = None
        self.reason = 'initial'

    def update(self, t, sm, valid, fresh):
        cs = sm['carState']
        rr = sm['radarTracks']
        self.reason = ''
        if not valid or not fresh or (not cs.canValid) or (not rr.radarTracksAvailable) or any(rr.errors.to_dict().values()):
            self.reason = 'unhealthy'
        elif not abs(cs.steeringAngleDeg) < 15 or not math.isfinite(cs.vEgo):
            self.reason = 'outside envelope'
        elif self.time is not None and (not 0 < t - self.time < 0.15):
            self.reason = 'timing'
        leads = sm['modelV2'].leadsV3
        if not leads or not all((leads[0].x, leads[0].y, leads[0].v)):
            self.reason = 'missing camera'
        self.time = t
        if self.reason:
            self.prev = {}
            return False
        cam = leads[0]
        readings = {'camera': (cam.x[0] - 1.52, cam.v[0] - cs.vEgo, 0.95)}
        if not math.isfinite(cam.prob) or not math.isfinite(cam.y[0]):
            self.reason = 'invalid camera'
        for p in rr.points:
            if p.motionState != 3 or abs(p.yRel) >= 1 or p.dRel > 15:
                continue
            if p.trackId in readings:
                self.reason = 'duplicate'
            readings[p.trackId] = (p.dRel, p.vRel, 0.45)
        for key, (dist, rate, tolerance) in readings.items():
            if not math.isfinite(dist) or not math.isfinite(rate):
                self.reason = 'invalid range'
                break
            if key in self.prev:
                before, velocity = self.prev[key]
                expected = before + 0.5 * (rate + velocity) * (t - self.prev_t)
                if abs(dist - expected) > tolerance:
                    self.reason = 'camera jump' if key == 'camera' else 'radar jump'
                    break
        self.prev = {k: (a, b) for k, (a, b, _) in readings.items() if math.isfinite(a) and math.isfinite(b)}
        self.prev_t = t
        return not self.reason

class ClosingEvidence:

    def __init__(self):
        self.samples = []
        self.last_id = None
        self.last_t = -1
        self.departing = False
        self.confirmed = False

    def update(self, t, track, ego, lead, points):
        self.departing = not lead.present or lead.vLead >= 0.5 or ego < 0.2
        if t - self.last_t > 0.15 or t <= self.last_t:
            self.samples = []
            self.confirmed = False
            self.departing = True
        self.last_t = t
        if track is None:
            self.samples = []
            self.confirmed = False
            if any((p.trackId == self.last_id and p.vRel >= -0.2 for p in points)):
                self.departing = True
            return False
        if self.last_id != track.identifier:
            self.samples = []
            self.confirmed = False
            if self.last_id is not None:
                self.departing = True
        self.last_id = track.identifier
        self.departing |= track.vRel >= -0.2
        if self.departing:
            self.samples = []
            self.confirmed = False
            return False
        self.samples = (self.samples + [ego + track.vRel])[-5:]
        if len(self.samples) >= 3 and abs(statistics.median(self.samples)) <= 0.15:
            self.confirmed = True
        return self.confirmed
'Replay-only secondary stop evidence. No changes to radar selection or MPC inputs.'

class CrossCheck:

    def __init__(self):
        self.identity = None
        self.count = 0
        self.previous = -1.0

    def update(self, t, sm, valid, fresh):
        r = sm['radarTracks']
        lead = sm['radarState'].leadOne
        v = sm['carState'].vEgo
        cam = sm['modelV2'].leadsV3[0]
        point = None
        if valid and fresh and r.radarTracksAvailable and sm['carState'].canValid and (not any(r.errors.to_dict().values())) and lead.present and lead.radar and (0.2 <= v <= 0.9) and (cam.prob >= 0.95) and (abs(cam.v[0]) < 0.25) and (abs(cam.y[0]) < 1) and (1 < cam.x[0] - 1.52 < 6) and (1 < lead.dRel < 6) and (abs(lead.vLead) < 1) and (abs(sm['carState'].steeringAngleDeg) < 15):
            selected = next((p for p in r.points if p.trackId == lead.radarTrackId), None)
            nearby = [p for p in r.points if abs(p.yRel) < 1 and 0 < p.dRel < 7 and (p.motionState in (1, 2, 3))]
            if selected is not None and abs(selected.yRel) > 3 and (selected.motionState == 1) and (len(nearby) == 1):
                p = nearby[0]
                if p.motionState == 3 and p.sourceBus == 1 and (528 <= p.sourceAddress <= 543) and (p.trackAge >= 3) and (abs(p.yRel + cam.y[0]) < 1) and (1 < p.dRel < 6) and (abs(p.dRel - (cam.x[0] - 1.52)) < 1) and (p.vRel < -0.2) and (abs(p.vRel + v) < 0.15):
                    point = p
        if point is None:
            self.count = 0
            self.identity = None
            return None
        key = (lead.radarTrackId, point.trackId)
        self.count = self.count + 1 if key == self.identity and 0 < t - self.previous < 0.1 else 1
        self.identity = key
        self.previous = t
        return (point.trackId, point.dRel) if self.count >= 5 else None

class TucsonStop:

    @staticmethod
    def applies(cp, sp):
        return bool(cp.carFingerprint == 'HYUNDAI_TUCSON_4TH_GEN' and cp.openpilotLongitudinalControl and cp.flags & HyundaiFlags.HYBRID and sp.flags & HyundaiFlagsSP.CCNC and sp.flags & HyundaiFlagsSP.RADAR_FULL_RADAR)

    def __init__(self, cp, sp):
        self.cp, self.sp = (cp, sp)
        self.kalman = KalmanParams(DT_MDL)
        self.health = ObservationCheck()
        self.prev_ns = 0
        self.reset()

    def reset(self):
        self.closing = ClosingEvidence()
        self.cross = CrossCheck()
        self.track = None
        self.last = self.match = self.distance = None
        self.stable = self.missing = 0
        self.ready = False

    def prepare(self, sm):
        baseline = sm['radarState']
        c = sm['carState']
        control = sm['carControl']
        limits = {'carState': 0.1, 'radarState': 0.1, 'modelV2': 0.15, 'radarTracks': 0.1, 'carControl': 0.1}
        ns = max((sm.logMonoTime[k] for k in limits))
        fresh = sm.logMonoTime['radarTracks'] > self.prev_ns and all((sm.valid[k] and 0 <= ns - sm.logMonoTime[k] < limit * 1000000000.0 for k, limit in limits.items()))
        self.prev_ns = sm.logMonoTime['radarTracks']
        t = ns * 1e-09
        if not (control.longActive and (not control.cruiseControl.override) and (not c.brakePressed) and (not c.gasPressed) and (c.vEgo >= 0) and self.health.update(t, sm, True, fresh)):
            self.reset()
            return baseline
        self.ready = True
        self.match = None
        rr = sm['radarTracks']
        lead = baseline.leadOne
        cam = sm['modelV2'].leadsV3[0]
        previous_pair = self.cross.identity
        extra = self.cross.update(t, sm, True, True)
        if extra is None and previous_pair == (lead.radarTrackId, self.last) and (self.stable >= 3) and lead.radar and (not any((pt.trackId == lead.radarTrackId for pt in rr.points))) and (0.2 <= c.vEgo <= 0.9) and (abs(lead.vLead) < 0.15) and (abs(lead.yRel) < 1) and (cam.prob >= 0.95) and (abs(cam.v[0]) < 0.15) and (abs(cam.y[0]) < 1):
            near = [pt for pt in rr.points if 0 < pt.dRel < 7 and abs(pt.yRel) < 1]
            if len(near) == 1:
                q = near[0]
                if q.trackId == self.last and q.sourceBus == 1 and (528 <= q.sourceAddress <= 543) and (q.motionState == 3) and (q.trackAge >= 3) and (abs(q.vRel + c.vEgo) < 0.15) and (1 < q.dRel < 6) and (abs(q.dRel - self.distance) < 0.45) and (abs(q.dRel - lead.dRel) < 1) and (abs(q.dRel - (cam.x[0] - 1.52)) < 1) and (abs(q.yRel + cam.y[0]) < 1):
                    extra = (q.trackId, q.dRel)
        p = stopped_tucson_track(self.cp, self.sp, rr, cam, lead, c.vEgo)
        if p is None:
            self.track = None
        else:
            if self.track is None or self.track.identifier != p.trackId:
                self.track = Track(p.trackId, p.vRel + c.vEgo, self.kalman)
            self.track.update(p.dRel, p.yRel, p.vRel, p.vRel + c.vEgo)
        qualified = self.closing.update(t, self.track, c.vEgo, lead, rr.points)
        if qualified and self.track is not None and (self.track.cnt >= 3):
            alt = baseline.as_builder()
            alt.leadOne = get_custom_yrel(self.cp, self.sp, self.track.get_RadarState(cam.prob), cam)
            if abs(alt.leadOne.vLead) < 0.5 and 1 < alt.leadOne.dRel < 6:
                self.match = (p.trackId, p.dRel)
            return alt.as_reader()
        self.match = extra
        return baseline

    def decide(self, sm, target):
        cs = sm['carState']
        if not self.ready or not (0 <= cs.vEgo <= 0.9 and target < 0):
            self.last = None
            self.stable = self.missing = 0
            return False
        if self.match is None and self.stable >= 3:
            ctx = {k: sm[k] for k in ('carState', 'radarState', 'modelV2', 'radarTracks')}
            ctx['safe_sample'] = True
            if continued_stop(ctx, self.last, self.stable, self.distance, target, True, self.missing):
                self.match = (self.last, sm['radarState'].leadOne.dRel)
        if self.match is not None:
            identifier, self.distance = self.match
            self.stable = self.stable + 1 if identifier == self.last else 1
            self.last = identifier
            self.missing = 0
        else:
            self.missing += 1
            lead = sm['radarState'].leadOne
            cam = sm['modelV2'].leadsV3[0]
            bridge = self.stable >= 3 and self.missing <= 4 and (not self.closing.departing) and lead.present and (not lead.radar) and (cam.prob >= 0.9) and (abs(lead.vLead) < 0.5) and (1 < lead.dRel < 6) and (abs(lead.dRel - self.distance) < 1) and (abs(lead.yRel) < 1) and (not any((p.motionState == 2 and abs(p.yRel) < 1 and (p.dRel < 8) for p in sm['radarTracks'].points)))
            if not bridge:
                self.last = None
                self.stable = 0
        return self.stable >= 3
