(ns trajec.tracking
  "Multi-ball tracking via constant-velocity Kalman filter.
   Manages track lifecycle: creation, update, gap-fill, completion."
  (:import [org.opencv.video KalmanFilter]
           [org.opencv.core Mat Scalar CvType]))

;; ---- Kalman filter helpers ------------------------------------------------

(defn- make-kalman
  "Create a 4-state (x y vx vy), 2-measurement (x y), 1-control Kalman filter
   seeded at the given pixel position.
   g-px-frame: gravity in pixels/frame² in Y-down pixel space (positive = ball falls down)."
  [[x y] g-px-frame]
  (let [kf  (KalmanFilter. 4 2 1 CvType/CV_32F)
        ;; Transition matrix: x'=x+vx, y'=y+vy
        F   (Mat/eye 4 4 CvType/CV_32F)
        _   (.put F 0 2 (float-array [1.0]))
        _   (.put F 1 3 (float-array [1.0]))
        ;; Measurement matrix: observe x,y
        H   (Mat/zeros 2 4 CvType/CV_32F)
        _   (.put H 0 0 (float-array [1.0]))
        _   (.put H 1 1 (float-array [1.0]))
        ;; Control matrix: gravity u=g_px_frame adds 0.5g to y and g to vy each frame
        B   (Mat/zeros 4 1 CvType/CV_32F)
        _   (.put B 1 0 (float-array [0.5]))   ; y  += 0.5 * g
        _   (.put B 3 0 (float-array [1.0]))   ; vy += g
        ;; Noise
        Q   (Mat/eye 4 4 CvType/CV_32F)
        _   (org.opencv.core.Core/multiply Q (Scalar/all 0.01) Q)
        R   (Mat/eye 2 2 CvType/CV_32F)
        _   (org.opencv.core.Core/multiply R (Scalar/all 10.0) R)
        P   (Mat/eye 4 4 CvType/CV_32F)
        _   (org.opencv.core.Core/multiply P (Scalar/all 100.0) P)
        ;; Seed state
        s   (Mat/zeros 4 1 CvType/CV_32F)
        _   (.put s 0 0 (float-array [(float x)]))
        _   (.put s 1 0 (float-array [(float y)]))]
    (.set_transitionMatrix kf F)
    (.set_measurementMatrix kf H)
    (.set_controlMatrix kf B)
    (.set_processNoiseCov kf Q)
    (.set_measurementNoiseCov kf R)
    (.set_errorCovPost kf P)
    (.set_statePost kf s)
    kf))

(defn- kf-predict
  "Predict next state with gravity control input.
   Returns {:pos [x y] :vel-px-frame [vx vy]}."
  [^KalmanFilter kf g-px-frame]
  (let [ctrl (Mat/zeros 1 1 CvType/CV_32F)
        _    (.put ctrl 0 0 (float-array [(float g-px-frame)]))
        pred (.predict kf ctrl)]
    {:pos          [(-> pred (.get 0 0) first)
                    (-> pred (.get 1 0) first)]
     :vel-px-frame [(-> pred (.get 2 0) first)
                    (-> pred (.get 3 0) first)]}))

(defn- kf-correct
  "Correct Kalman filter with observed [x y].
   Returns {:pos [x y] :vel-px-frame [vx vy]} from corrected state."
  [^KalmanFilter kf [x y]]
  (let [meas (Mat/zeros 2 1 CvType/CV_32F)
        _    (.put meas 0 0 (float-array [(float x)]))
        _    (.put meas 1 0 (float-array [(float y)]))
        corr (.correct kf meas)]
    {:pos          [(-> corr (.get 0 0) first)
                    (-> corr (.get 1 0) first)]
     :vel-px-frame [(-> corr (.get 2 0) first)
                    (-> corr (.get 3 0) first)]}))

(defn- kf-seed-velocity!
  "Set Kalman position+velocity state from the two tentative detections.
   Called once when promoting tentative → active so the first prediction
   follows the ball's actual trajectory rather than predicting zero velocity."
  [^KalmanFilter kf dets]
  (let [d1        (first dets)
        d2        (last dets)
        [cx2 cy2] (:center d2)
        [cx1 cy1] (:center d1)
        dt        (max 1 (- (or (:frame d2) 1) (or (:frame d1) 0)))
        vx        (/ (- cx2 cx1) (double dt))
        vy        (/ (- cy2 cy1) (double dt))
        s         (Mat/zeros 4 1 CvType/CV_32F)]
    (.put s 0 0 (float-array [(float cx2)]))
    (.put s 1 0 (float-array [(float cy2)]))
    (.put s 2 0 (float-array [(float vx)]))
    (.put s 3 0 (float-array [(float vy)]))
    (.set_statePost kf s)
    (.set_statePre  kf s)))

;; ---- Track data structure -------------------------------------------------

(defn- new-track [id detection px-per-in origin-px actual-fps]
  ;; Gravity in pixel/frame² (Y-down space, so positive: ball falls = y increases)
  ;; g_phys = -384 in/s² (Y-up); g_px = -g_phys * px_per_in / fps²
  (let [center     (:center detection)
        g-px-frame (/ (* 384.0 px-per-in) (* actual-fps actual-fps))
        kf         (make-kalman center g-px-frame)]
    {:id           id
     :status       :tentative   ; promoted to :active after TENTATIVE-HITS-NEEDED hits
     :hits         1
     :kalman       kf
     :detections   [detection]
     :missed       0
     :px-per-in    px-per-in
     :origin-px    origin-px
     :actual-fps   actual-fps
     :g-px-frame   g-px-frame}))

(defn- px->in
  "Convert pixel [x y] to physical inches with Y-up convention.
   origin-px is [ox oy] in pixel space (Y-down).
   Result: x-in = (x-px - ox) / px-per-in
           y-in = (oy - y-px) / px-per-in  (flip Y)"
  [[x y] [ox oy] px-per-in]
  [(/ (- x ox) px-per-in)
   (/ (- oy y) px-per-in)])

;; ---- Tracker state --------------------------------------------------------

(def ^:private MAX-MISSED 20)
(def ^:private STATIC-WINDOW 15)
(def ^:private STATIC-THRESHOLD-PX 10.0)
;; A detection must be seen for this many consecutive frames before the
;; track is promoted to :active and shown in output.
(def ^:private TENTATIVE-HITS-NEEDED 2)

;; Minimum number of (speed, blur-excess) data points before we trust the fit.
;; Until then the fallback value is used.
(def ^:private BLUR-FIT-MIN-POINTS 10)
(def ^:private BLUR-FIT-MIN-SPEED-PX 3.0)   ; ignore near-stationary frames
(def BLUR-SCALE-FALLBACK 8.0)

(defn fitted-blur-scale
  "Least-squares slope through the origin for blur-excess = scale * speed.
   Returns nil when not enough data."
  [sum-xy sum-xx n]
  (when (and (>= n BLUR-FIT-MIN-POINTS) (pos? sum-xx))
    (/ sum-xy sum-xx)))

(defn make-tracker
  "Return a new tracker state map.
   blur-scale is estimated automatically from matched detections;
   BLUR-SCALE-FALLBACK is used until enough data accumulates."
  [px-per-in origin-px max-gate-px actual-fps]
  {:tracks        []
   :next-id       1
   :px-per-in     px-per-in
   :origin-px     origin-px
   :max-gate-px   max-gate-px
   :actual-fps    actual-fps
   ;; Online blur-scale estimation: major - minor = blur-scale * speed_px
   :blur-sum-xy   0.0
   :blur-sum-xx   0.0
   :blur-n        0})

(defn- dist [[x1 y1] [x2 y2]]
  (Math/sqrt (+ (Math/pow (- x2 x1) 2) (Math/pow (- y2 y1) 2))))

(defn- is-static?
  "True if track centroid hasn't moved beyond threshold in last N detections."
  [track]
  (let [dets (:detections track)]
    (when (>= (count dets) STATIC-WINDOW)
      (let [recent   (take-last STATIC-WINDOW dets)
            centers  (map :center recent)
            first-c  (first centers)
            max-move (apply max (map #(dist first-c %) centers))]
        (<= max-move STATIC-THRESHOLD-PX)))))

(defn- predict-state [track]
  (kf-predict (:kalman track) (:g-px-frame track)))

(defn- update-track [track detection]
  (let [{:keys [pos vel-px-frame]} (kf-correct (:kalman track) (:center detection))
        fps        (:actual-fps track)
        px-per-in  (:px-per-in track)
        ;; Convert velocity: px/frame → in/s (Y-up: flip vy sign)
        vx-in-s    (/ (* (first  vel-px-frame) fps) px-per-in)
        vy-in-s    (/ (* (- (second vel-px-frame)) fps) px-per-in)
        det-with-in (assoc detection
                      :physical    (px->in pos (:origin-px track) px-per-in)
                      :velocity-in-s [vx-in-s vy-in-s])]
    (-> track
        (update :detections conj det-with-in)
        (assoc  :missed 0)
        (assoc  :status :active))))

(defn- miss-track [track pred-pos pred-vel frame-idx real-time-s]
  ;; kf-predict was already called in step when building active-preds.
  ;; Store a synthetic detection at the predicted position so the trajectory
  ;; has no holes — the Kalman bridges gaps in detection.
  (let [missed    (inc (:missed track))
        px-per-in (:px-per-in track)
        fps       (:actual-fps track)
        [vx vy]   pred-vel
        vx-in-s   (/ (* vx fps) px-per-in)
        vy-in-s   (/ (* (- vy) fps) px-per-in)
        interp    {:center        pred-pos
                   :physical      (px->in pred-pos (:origin-px track) px-per-in)
                   :velocity-in-s [vx-in-s vy-in-s]
                   :frame         frame-idx
                   :real-time-s   real-time-s
                   :interpolated  true}]
    (if (>= missed MAX-MISSED)
      (do (println (format "  [track %d] COMPLETE via timeout: %d detections, %d misses"
                           (:id track) (count (:detections track)) missed))
          (assoc track :status :complete :missed missed))
      (-> track
          (update :detections conj interp)
          (assoc :missed missed :status :active)))))

(defn- match-detections!
  "Greedy nearest-neighbour matching of detections to predicted track positions.
   Accepts a match if the nearest unmatched detection is within max-gate-px.
   Mutates matched-atom and unmatched-dets-atom."
  [preds max-gate-px matched-atom unmatched-dets-atom]
  (doseq [{:keys [track pos]} preds]
    (let [best (->> @unmatched-dets-atom
                    (sort-by #(dist pos (:center %)))
                    first)]
      (when (and best (< (dist pos (:center best)) max-gate-px))
        (swap! matched-atom assoc (:id track) best)
        (swap! unmatched-dets-atom (fn [ds] (remove #(= % best) ds)))))))

(defn step
  "Advance tracker by one frame's detections.
   Implements two-stage initiation: new detections start as :tentative and
   are promoted to :active only after TENTATIVE-HITS-NEEDED consecutive hits.
   A single miss deletes a tentative track immediately.
   Missed active frames are gap-filled with Kalman-predicted positions."
  [tracker detections frame-idx real-time-s]
  (let [{:keys [tracks next-id px-per-in origin-px max-gate-px actual-fps
                blur-sum-xy blur-sum-xx blur-n]} tracker

        active     (filter #(= :active    (:status %)) tracks)
        tentative  (filter #(= :tentative (:status %)) tracks)
        closed     (filter #(= :complete  (:status %)) tracks)

        ;; --- Pass 1: match detections to confirmed active tracks ---
        active-preds   (mapv (fn [t]
                               (let [{:keys [pos vel-px-frame]} (predict-state t)]
                                 {:track t :pos pos :vel-px-frame vel-px-frame}))
                             active)
        active-matched (atom {})
        remaining-dets (atom (vec detections))
        _              (match-detections! active-preds max-gate-px
                                          active-matched remaining-dets)

        ;; --- Pass 2: match remaining detections to tentative tracks ---
        ;; Tentative tracks use their last detection center as prediction (no velocity)
        tent-preds     (mapv (fn [t]
                               {:track t
                                :pos   (:center (last (:detections t)))
                                :vel-px-frame [0.0 0.0]})
                             tentative)
        tent-matched   (atom {})
        _              (match-detections! tent-preds max-gate-px
                                          tent-matched remaining-dets)

        ;; --- Update active tracks ---
        updated-active
        (mapv (fn [{:keys [track pos vel-px-frame]}]
                (if-let [det (get @active-matched (:id track))]
                  (update-track track det)
                  (miss-track track pos vel-px-frame frame-idx real-time-s)))
              active-preds)

        ;; --- Update tentative tracks: hit → kf-correct + maybe promote; miss → discard ---
        updated-tent
        (keep (fn [t]
                (if-let [det (get @tent-matched (:id t))]
                  (let [_        (kf-correct (:kalman t) (:center det))  ; keep Kalman current
                        new-hits (inc (:hits t))
                        updated  (-> t
                                     (update :detections conj det)
                                     (assoc :hits new-hits :missed 0))]
                    (if (>= new-hits TENTATIVE-HITS-NEEDED)
                      (let [dets (:detections updated)
                            d1   (first dets)
                            d2   (last dets)
                            dt   (max 1 (- (or (:frame d2) 1) (or (:frame d1) 0)))
                            vx   (/ (- (first (:center d2)) (first (:center d1))) (double dt))
                            vy   (/ (- (second (:center d2)) (second (:center d1))) (double dt))]
                        (kf-seed-velocity! (:kalman updated) dets)
                        (println (format "  [track %d] PROMOTED at frame %d  pos=%.0f,%.0f  vel=%.1f,%.1f px/frame"
                                         (:id t) (:frame det)
                                         (first (:center det)) (second (:center det))
                                         vx vy))
                        (assoc updated :status :active))
                      updated))
                  (do (println (format "  [track %d] tentative DISCARDED after %d hit(s)"
                                       (:id t) (:hits t)))
                      nil)))  ; miss → discard tentative track
              tentative)

        ;; --- New tentative tracks from still-unmatched detections ---
        ;; Skip detections that fall within an active track's gate — they belong
        ;; to that track and just failed the blur-shape check. Spawning a new track
        ;; for them causes fragmentation (multiple IDs per ball).
        spawn-dets
        (remove (fn [det]
                  (some #(< (dist (:center det) (:pos %)) max-gate-px) active-preds))
                @remaining-dets)

        new-tracks
        (mapv (fn [[i det]]
                (new-track (+ next-id i) det px-per-in origin-px actual-fps))
              (map-indexed vector spawn-dets))

        ;; --- Collect blur-calibration data from active matches ---
        new-pts    (for [{:keys [track vel-px-frame]} active-preds
                         :let [[vx vy]   vel-px-frame
                               speed-px  (Math/sqrt (+ (* vx vx) (* vy vy)))
                               det       (get @active-matched (:id track))]
                         :when (and det (> speed-px BLUR-FIT-MIN-SPEED-PX))
                         :let [minor  (or (:minor-axis det) 1.0)
                               major  (or (:major-axis det) minor)
                               excess (- major minor)]
                         :when (pos? excess)]
                     [speed-px excess])
        new-sum-xy (reduce + blur-sum-xy (map (fn [[s e]] (* s e)) new-pts))
        new-sum-xx (reduce + blur-sum-xx (map (fn [[s _]] (* s s)) new-pts))
        new-n      (+ blur-n (count new-pts))]

    (-> tracker
        (assoc  :tracks (vec (concat updated-active updated-tent new-tracks closed)))
        (update :next-id + (count new-tracks))
        (assoc  :blur-sum-xy new-sum-xy
                :blur-sum-xx new-sum-xx
                :blur-n      new-n))))

(defn active-tracks [tracker]
  (filter #(= :active (:status %)) (:tracks tracker)))

(defn complete-tracks [tracker]
  (filter #(= :complete (:status %)) (:tracks tracker)))

(defn finalize
  "Mark all active tracks as complete (end of video)."
  [tracker]
  (update tracker :tracks
          (fn [ts]
            (mapv (fn [t]
                    (if (= :active (:status t))
                      (assoc t :status :complete)
                      t))
                  ts))))

(defn all-complete-tracks
  "Return all tracks from a finalized tracker, filtering out static/noise tracks.
   Requires at least 5 detections to be considered a real trajectory."
  [tracker]
  (let [all    (:tracks (finalize tracker))
        _      (println (format "  [filter] total complete tracks: %d" (count all)))
        _      (doseq [t all]
                 (println (format "    track %d: status=%s dets=%d"
                                  (:id t) (name (:status t)) (count (:detections t)))))
        moving (remove is-static? all)
        _      (println (format "  [filter] after remove-static: %d" (count moving)))
        result (filter #(>= (count (:detections %)) 5) moving)
        _      (println (format "  [filter] after min-5-dets: %d" (count result)))]
    result))
