# Følger personer mellom kamerabilder og beregner antallet per sekund.
# Hver boks har formen [y0, x0, y1, x1, score] med verdier mellom 0 og 1.

from collections import deque


def median_count(counts):
    # Øvre median ved partall gir alltid et helt antall personer.
    if not counts:
        return 0
    return sorted(counts)[len(counts) // 2]


def iou(a, b):
    y0 = max(a[0], b[0])
    x0 = max(a[1], b[1])
    y1 = min(a[2], b[2])
    x1 = min(a[3], b[3])
    inter = max(0.0, y1 - y0) * max(0.0, x1 - x0)
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


class Track:
    def __init__(self, track_id, box, t):
        self.id = track_id
        self.box = list(box[:4])
        self.score = box[4]
        self.first_seen = t
        self.last_seen = t
        self.hits = 1
        # Bilder uten treff får null i snittet.
        self.history = deque()
        self.counted = False
        self.last_keep = None

    def mean_score(self, since):
        scores = [score for t, score in self.history if t >= since]
        return sum(scores) / len(scores) if scores else 0.0


class HysteresisTracker:
    def __init__(self, high=0.5, low=0.25, min_iou=0.3, max_age=1.0,
                 min_hits=1, confirm_window=None, confirm_score=0.6,
                 fast_window=0.5, fast_score=0.8, drop_score=0.3,
                 keep_window=None, keep_score=0.55):
        self.high = high
        self.low = low
        self.min_iou = min_iou
        self.max_age = max_age
        self.min_hits = min_hits
        self.confirm_window = confirm_window
        self.confirm_score = confirm_score
        self.fast_window = fast_window
        self.fast_score = fast_score
        self.drop_score = drop_score
        self.keep_window = keep_window
        self.keep_score = keep_score
        self.tracks = []
        self.next_id = 1

    def params(self):
        params = {
            "high": self.high,
            "low": self.low,
            "min_iou": self.min_iou,
            "max_age_s": self.max_age,
            "min_hits": self.min_hits,
        }
        if self.confirm_window is None:
            return params

        params.update({
            "confirm_window_s": self.confirm_window,
            "confirm_score": self.confirm_score,
            "fast_window_s": self.fast_window,
            "fast_score": self.fast_score,
            "drop_score": self.drop_score,
        })
        if self.keep_window is not None:
            params.update({
                "keep_window_s": self.keep_window,
                "keep_score": self.keep_score,
            })
        return params

    def _match(self, tracks, boxes, t):
        # Størst overlapp får førstevalg når flere bokser passer samme spor.
        pairs = sorted(
            (
                (iou(track.box, box), ti, bi)
                for ti, track in enumerate(tracks)
                for bi, box in enumerate(boxes)
            ),
            reverse=True,
        )
        used_tracks = set()
        used_boxes = set()
        for overlap, ti, bi in pairs:
            if overlap < self.min_iou:
                break
            if ti in used_tracks or bi in used_boxes:
                continue
            used_tracks.add(ti)
            used_boxes.add(bi)
            track = tracks[ti]
            box = boxes[bi]
            track.box = list(box[:4])
            track.score = box[4]
            track.last_seen = t
            track.hits += 1

        unmatched_tracks = [track for i, track in enumerate(tracks) if i not in used_tracks]
        unmatched_boxes = [box for i, box in enumerate(boxes) if i not in used_boxes]
        return unmatched_tracks, unmatched_boxes

    def update(self, t, boxes):
        strong = [box for box in boxes if box[4] >= self.high]
        weak = [box for box in boxes if self.low <= box[4] < self.high]

        # Svake treff kan beholde et spor, men får ikke starte et nytt.
        unmatched_tracks, new_boxes = self._match(self.tracks, strong, t)
        self._match(unmatched_tracks, weak, t)

        # Modellen kan gi to bokser rundt samme person.
        for box in sorted(new_boxes, key=lambda b: b[4], reverse=True):
            if any(iou(track.box, box) >= self.min_iou for track in self.tracks):
                continue
            self.tracks.append(Track(self.next_id, box, t))
            self.next_id += 1

        self.tracks = [
            track for track in self.tracks
            if t - track.last_seen <= self.max_age
        ]
        if self.confirm_window is not None:
            for track in self.tracks:
                self._update_counted(track, t)
        return self.confirmed()

    def _update_counted(self, track, t):
        score = track.score if track.last_seen == t else 0.0
        track.history.append((t, score))
        while track.history[0][0] < t - self.confirm_window:
            track.history.popleft()

        age = t - track.first_seen
        if (not track.counted and age >= self.fast_window
                and track.mean_score(t - self.fast_window) >= self.fast_score):
            track.counted = True
            track.last_keep = t
        if age >= self.confirm_window:
            mean = track.mean_score(t - self.confirm_window)
            if mean >= self.keep_score:
                track.last_keep = t
            if mean >= self.confirm_score:
                track.counted = True
                track.last_keep = t
            elif mean < self.drop_score:
                track.counted = False
        # En stol kunne ellers bli stående som person med lav score.
        if (track.counted and self.keep_window is not None
                and t - track.last_keep > self.keep_window):
            track.counted = False

    def confirmed(self):
        return [
            track for track in self.tracks
            if track.hits >= self.min_hits
            and (self.confirm_window is None or track.counted)
        ]
