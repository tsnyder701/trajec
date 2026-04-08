(ns trajec.registration
  "Frame registration via Lucas-Kanade optical flow on auto-detected features.
   Automatically detects strong corners in the reference frame, tracks them
   reference→current per frame (no rolling state, no drift), uses RANSAC to
   identify the inliers that agree on a consistent motion, then selects up to
   SELECT-INLIERS spatially-distributed inliers for the final homography."
  (:import [org.opencv.core Mat MatOfPoint MatOfPoint2f MatOfByte Point Size TermCriteria]
           [org.opencv.video Video]
           [org.opencv.calib3d Calib3d]
           [org.opencv.imgproc Imgproc]))

(def ^:private LK-WIN            (Size. 63 63))
(def ^:private LK-LEVELS         5)
(def ^:private LK-CRIT           (TermCriteria.
                                    (bit-or TermCriteria/EPS TermCriteria/MAX_ITER)
                                    40 0.01))
(def ^:private MIN-TRACK-PTS     4)
(def ^:private MAX-TRACK-ERR     25.0)
(def ^:private DETECT-CANDIDATES 50)  ; auto-detect this many corner candidates
(def ^:private SELECT-INLIERS    16)  ; keep this many spatially-distributed inliers

;; ---- helpers ----------------------------------------------------------------

(defn- to-m2f [pts]
  (let [m (MatOfPoint2f.)]
    (.fromList m (mapv (fn [[x y]] (Point. x y)) pts))
    m))

(defn- from-m2f [^MatOfPoint2f m]
  (mapv (fn [^Point p] [(.-x p) (.-y p)]) (.toList m)))

(defn- to-gray [mat]
  (let [g (Mat.)]
    (Imgproc/cvtColor mat g Imgproc/COLOR_BGR2GRAY)
    g))

(defn- track-points
  "LK optical flow from prev-gray to curr-gray.
   Returns {:positions [[x y]...] :indices [i...]} keeping only points
   where status=1 and LK residual error < MAX-TRACK-ERR."
  [prev-gray curr-gray in-positions in-indices]
  (let [prev-m   (to-m2f in-positions)
        curr-m   (MatOfPoint2f.)
        status   (MatOfByte.)
        err      (org.opencv.core.MatOfFloat.)
        _        (Video/calcOpticalFlowPyrLK
                   prev-gray curr-gray prev-m curr-m status err
                   LK-WIN LK-LEVELS LK-CRIT)
        stats    (mapv #(int (.intValue %)) (.toList status))
        errors   (mapv float (.toList err))
        curr-pts (from-m2f curr-m)]
    (reduce (fn [acc [local-i s]]
              (if (and (= 1 s) (< (nth errors local-i) MAX-TRACK-ERR))
                {:positions (conj (:positions acc) (nth curr-pts   local-i))
                 :indices   (conj (:indices   acc) (nth in-indices local-i))}
                acc))
            {:positions [] :indices []}
            (map-indexed vector stats))))

(defn- detect-features
  "Auto-detect up to n Shi-Tomasi corners in gray image.
   Returns [[x y] ...] or nil if fewer than MIN-TRACK-PTS found."
  [gray n]
  (let [corners (MatOfPoint.)]
    (Imgproc/goodFeaturesToTrack gray corners n 0.01 15)
    (let [pts (mapv (fn [^Point p] [(.-x p) (.-y p)]) (.toList corners))]
      (when (>= (count pts) MIN-TRACK-PTS)
        pts))))

(defn- ransac-inlier-flags
  "Compute RANSAC homography mapping curr-pts → ref-pts.
   Returns {:H matrix :flags [bool...]} where true = RANSAC inlier.
   Returns nil if computation fails or too few points."
  [ref-pts curr-pts]
  (when (>= (count ref-pts) MIN-TRACK-PTS)
    (let [mask (Mat.)
          H    (Calib3d/findHomography (to-m2f curr-pts) (to-m2f ref-pts)
                                       Calib3d/RANSAC 3.0 mask)]
      (when (and H (not (.empty H)))
        {:H     H
         :flags (mapv (fn [i] (pos? (int (aget (.get mask i 0) 0))))
                      (range (count ref-pts)))}))))

(defn- select-grid-subset
  "From (ref-pt, curr-pt) pairs filtered by inlier-flags, select up to
   max-pts that are spatially distributed across the frame.
   Divides the frame into a grid and keeps one point per cell."
  [ref-pts curr-pts inlier-flags frame-width frame-height max-pts]
  (let [cols     (max 1 (int (Math/ceil (Math/sqrt max-pts))))
        rows     (max 1 (int (Math/ceil (/ max-pts cols))))
        cell-w   (/ (double frame-width)  cols)
        cell-h   (/ (double frame-height) rows)
        cell-map (reduce (fn [m [rp cp in?]]
                           (if (not in?)
                             m
                             (let [col (min (dec cols) (int (/ (first  rp) cell-w)))
                                   row (min (dec rows) (int (/ (second rp) cell-h)))]
                               (if (contains? m [col row])
                                 m
                                 (assoc m [col row] [rp cp])))))
                         {}
                         (map vector ref-pts curr-pts inlier-flags))
        pairs    (vals cell-map)]
    {:sel-ref  (mapv first  pairs)
     :sel-curr (mapv second pairs)}))

(defn- warp [frame H {:keys [width height]}]
  (if (or (nil? H) (.empty H))
    frame
    (let [out (Mat.)]
      (Imgproc/warpPerspective frame out H (Size. (double width) (double height)))
      out)))

;; ---- public API -------------------------------------------------------------

(defn scan-tracking
  "Auto-detect features in ref-mat and track them through all frames.
   Returns {:ref-points [[x y]...] :frames [{:frame n :positions [[x y]-or-nil...]} ...]}.
   nil in :positions means that point was not successfully tracked in that frame."
  [cap total-frames ref-mat]
  (println "  Auto-detecting reference features for registration scan...")
  (let [ref-gray (to-gray ref-mat)
        ref-pts  (detect-features ref-gray DETECT-CANDIDATES)]
    (if (nil? ref-pts)
      (do (println "  WARNING: could not detect enough features.")
          {:ref-points [] :frames []})
      (let [n-pts   (count ref-pts)
            all-idx (vec (range n-pts))
            results (transient [])]
        (println (format "  Detected %d reference features. Scanning %d frames..." n-pts total-frames))
        (.set cap org.opencv.videoio.Videoio/CAP_PROP_POS_FRAMES 0.0)
        (loop [frame-n 0]
          (when (< frame-n total-frames)
            (when (zero? (mod frame-n 100))
              (print (format "\r    frame %d / %d" frame-n total-frames))
              (flush))
            (let [frame (Mat.)
                  ok    (.read cap frame)
                  pt-list
                  (if ok
                    (let [curr-gray (to-gray frame)
                          tracked   (track-points ref-gray curr-gray ref-pts all-idx)
                          pos-map   (zipmap (:indices tracked) (:positions tracked))]
                      (mapv #(get pos-map %) (range n-pts)))
                    (vec (repeat n-pts nil)))]
              (conj! results {:frame frame-n :positions pt-list})
              (recur (inc frame-n)))))
        (println (format "\r    Scan complete: %d frames.                " total-frames))
        {:ref-points ref-pts
         :frames     (persistent! results)}))))

(defn make-registrar
  "Return a fn: Mat → registered Mat using auto-detected reference features.
   Per frame:
     1. Detects DETECT-CANDIDATES corners in ref-mat automatically.
     2. Tracks all of them reference→current via LK (no rolling state, no drift).
     3. RANSAC identifies the inliers that agree on a consistent motion model.
     4. Selects up to SELECT-INLIERS spatially-distributed inliers from the grid.
     5. Computes final homography from those points and warps the frame.
   Falls back to identity warp if too few points track or agree."
  [ref-mat frame-size]
  (let [ref-gray (to-gray ref-mat)
        ref-pts  (detect-features ref-gray DETECT-CANDIDATES)]
    (if (nil? ref-pts)
      (do (println "  WARNING: could not auto-detect features. Registration disabled.")
          (fn [frame] frame))
      (let [all-idx (vec (range (count ref-pts)))
            w       (double (:width  frame-size))
            h       (double (:height frame-size))]
        (println (format "  Registration: auto-detected %d reference features." (count ref-pts)))
        (fn [frame]
          (let [curr-gray (to-gray frame)
                tracked   (track-points ref-gray curr-gray ref-pts all-idx)]
            (if (< (count (:indices tracked)) MIN-TRACK-PTS)
              frame
              (let [t-ref  (mapv #(nth ref-pts %) (:indices tracked))
                    t-curr (:positions tracked)]
                (if-let [{:keys [H flags]} (ransac-inlier-flags t-ref t-curr)]
                  (let [{:keys [sel-ref sel-curr]}
                        (select-grid-subset t-ref t-curr flags w h SELECT-INLIERS)]
                    (if (< (count sel-ref) MIN-TRACK-PTS)
                      frame
                      (let [final-H (Calib3d/findHomography
                                      (to-m2f sel-curr) (to-m2f sel-ref) 0 3.0)]
                        (warp frame final-H frame-size))))
                  frame)))))))))
