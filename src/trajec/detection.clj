(ns trajec.detection
  "Ball detection via HSV thresholding + ellipse fitting.
   Returns per-frame detection maps."
  (:import [org.opencv.core Mat Scalar Size MatOfPoint MatOfPoint2f RotatedRect]
           [org.opencv.imgproc Imgproc CLAHE]))

;; Default HSV thresholds for bright yellow — overridden by setup
(def DEFAULT-HSV
  {:h-min 20 :h-max 38
   :s-min 140 :s-max 255
   :v-min 140 :v-max 255
   :size-tolerance 25     ; percent — minor axis must be within ±N% of expected
   :ecc-min-pct    0      ; minimum eccentricity ×100 (0=circle ok)
   :ecc-max-pct    80})   ; maximum eccentricity ×100 (80 ≈ major/minor 1.67)

(defn- clahe-v-channel
  "Apply CLAHE to the V channel of an HSV Mat to normalize local illumination.
   Returns a new HSV Mat with equalized brightness — shadow regions become
   more detectable without blowing out the highlights."
  [^Mat hsv]
  (let [channels (java.util.ArrayList.)
        _        (org.opencv.core.Core/split hsv channels)
        v-chan   (.get channels 2)
        clahe    (Imgproc/createCLAHE 3.0 (Size. 8.0 8.0))
        v-eq     (Mat.)
        _        (.apply clahe v-chan v-eq)
        _        (.set channels 2 v-eq)
        result   (Mat.)
        _        (org.opencv.core.Core/merge channels result)]
    result))

(defn- hsv-mask
  "Return binary mask isolating pixels matching HSV thresholds.
   Applies CLAHE to V channel first so shadow regions are captured."
  [frame {:keys [h-min h-max s-min s-max v-min v-max]}]
  (let [hsv      (Mat.)
        _        (Imgproc/cvtColor frame hsv Imgproc/COLOR_BGR2HSV)
        hsv-eq   (clahe-v-channel hsv)
        mask     (Mat.)]
    (org.opencv.core.Core/inRange
      hsv-eq
      (Scalar. h-min s-min v-min)
      (Scalar. h-max s-max v-max)
      mask)
    mask))

(defn- morphological-clean
  "Open to remove noise, then close with a larger kernel to bridge shadow gaps."
  [mask kernel-size]
  (let [k-open  (Imgproc/getStructuringElement
                  Imgproc/MORPH_ELLIPSE (Size. 5.0 5.0))
        k-close (Imgproc/getStructuringElement
                  Imgproc/MORPH_ELLIPSE (Size. (double kernel-size) (double kernel-size)))
        opened  (Mat.)
        closed  (Mat.)]
    (Imgproc/morphologyEx mask opened Imgproc/MORPH_OPEN k-open)
    (Imgproc/morphologyEx opened closed Imgproc/MORPH_CLOSE k-close)
    closed))

(defn- contour-solidity
  "Ratio of contour area to its convex hull area."
  [^MatOfPoint contour]
  (let [hull-idx (org.opencv.core.MatOfInt.)
        _        (Imgproc/convexHull contour hull-idx)
        c-area   (Imgproc/contourArea contour)
        ;; Reconstruct hull point list from index list
        pts      (.toList contour)
        hull-pts (MatOfPoint.)
        _        (.fromList hull-pts
                    (mapv #(nth pts %) (.toList hull-idx)))
        h-area   (Imgproc/contourArea hull-pts)]
    (if (pos? h-area) (/ c-area h-area) 0.0)))

(defn- inside-rect?
  "True if point [x y] is inside [x1 y1 x2 y2]."
  [[x y] [x1 y1 x2 y2]]
  (and (>= x x1) (<= x x2) (>= y y1) (<= y y2)))

(defn- allowed-center?
  "True if [cx cy] passes exclusion/inclusion filters:
   - Must NOT be inside exclusion-rect (if set)
   - Must be inside at least one tracking-rect (if any are set)"
  [cx cy exclusion-rect tracking-rects]
  (let [pt [cx cy]]
    (and (not (and exclusion-rect (inside-rect? pt exclusion-rect)))
         (or (empty? tracking-rects)
             (some #(inside-rect? pt %) tracking-rects)))))

(defn detect-balls
  "Detect yellow balls in a registered frame.

   opts map keys:
     :exclusion-rect  - [x1 y1 x2 y2] drop detections inside this zone
     :tracking-rects  - [[x1 y1 x2 y2] ...] only track inside these zones
                        (empty = whole frame)"
  ([frame hsv-params expected-px frame-meta]
   (detect-balls frame hsv-params expected-px frame-meta {}))
  ([frame hsv-params expected-px {:keys [index real-time-s verbose]}
    {:keys [exclusion-rect tracking-rects]}]
   (let [tol       (/ (double (or (:size-tolerance hsv-params) 25)) 100.0)
         ecc-min   (/ (double (or (:ecc-min-pct hsv-params) 0))  100.0)
         ecc-max   (/ (double (or (:ecc-max-pct hsv-params) 80)) 100.0)
         close-px  (max 7 (int (* expected-px 0.4)))
         mask      (-> (hsv-mask frame hsv-params)
                       (morphological-clean close-px))
         contours  (java.util.ArrayList.)
         _         (Imgproc/findContours mask contours (Mat.)
                     Imgproc/RETR_EXTERNAL Imgproc/CHAIN_APPROX_SIMPLE)
         min-minor (* expected-px (- 1.0 tol))
         max-minor (* expected-px (+ 1.0 tol))
         results
         (keep
           (fn [^MatOfPoint contour]
             (let [c2f  (MatOfPoint2f.)
                   _    (.convertTo contour c2f org.opencv.core.CvType/CV_32F)
                   area (Imgproc/contourArea contour)]
               (when (and (>= area (* min-minor min-minor 0.2))
                          (>= (.rows c2f) 5))
                 (let [^RotatedRect ellipse (Imgproc/fitEllipse c2f)
                       sz     (.size ellipse)
                       minor  (min (.-width sz) (.-height sz))
                       major  (max (.-width sz) (.-height sz))
                       ecc    (Math/sqrt (max 0.0 (- 1.0 (Math/pow (/ minor major) 2.0))))
                       solid  (contour-solidity contour)
                       center (.center ellipse)
                       cx     (.-x center)
                       cy     (.-y center)
                       pass?  (and (<= min-minor minor max-minor)
                                   (<= ecc-min ecc ecc-max)
                                   (>= solid 0.5)
                                   (allowed-center? cx cy exclusion-rect tracking-rects))]
                   (when verbose
                     (when-not pass?
                       (println (format "    [det REJECT frame %d] center=%.0f,%.0f minor=%.1f(range %.1f-%.1f) ecc=%.2f(range %.2f-%.2f) solid=%.2f"
                                        index cx cy minor min-minor max-minor ecc ecc-min ecc-max solid))))
                   (when pass?
                     {:center      [cx cy]
                      :ellipse     ellipse
                      :minor-axis  minor
                      :major-axis  major
                      :angle-deg   (.-angle ellipse)
                      :area-px     area
                      :frame       index
                      :real-time-s real-time-s})))))
           (seq contours))]
     results)))

(defn find-ellipses-unconstrained
  "Find all HSV-matching ellipses in frame with no size filter.
   Used for scale calibration — returns every plausible ball-shaped blob.
   Each result: {:minor-axis px :major-axis px :center [x y] :ellipse RotatedRect}"
  [frame hsv-params]
  (let [mask     (-> (hsv-mask frame hsv-params) (morphological-clean 15))
        contours (java.util.ArrayList.)
        _        (Imgproc/findContours mask contours (Mat.)
                                       Imgproc/RETR_EXTERNAL Imgproc/CHAIN_APPROX_SIMPLE)]
    (keep (fn [^MatOfPoint contour]
            (let [c2f (MatOfPoint2f.)
                  _   (.convertTo contour c2f org.opencv.core.CvType/CV_32F)]
              (when (>= (.rows c2f) 5)
                (let [^RotatedRect ell (Imgproc/fitEllipse c2f)
                      sz    (.size ell)
                      minor (min (.-width sz) (.-height sz))
                      major (max (.-width sz) (.-height sz))
                      solid (contour-solidity contour)]
                  (when (and (< (/ major minor) 4.0)
                             (> solid 0.5)
                             (> minor 5.0))          ; skip tiny noise
                    {:minor-axis minor
                     :major-axis major
                     :center     [(.-x (.center ell)) (.-y (.center ell))]
                     :ellipse    ell})))))
          (seq contours))))

(defn detection-mask-preview
  "Return an BGR visualization of the HSV mask for setup tuning."
  [frame hsv-params]
  (let [mask    (-> (hsv-mask frame hsv-params)
                    (morphological-clean 15))
        preview (Mat.)]
    (Imgproc/cvtColor mask preview Imgproc/COLOR_GRAY2BGR)
    preview))
