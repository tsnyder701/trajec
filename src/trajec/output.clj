(ns trajec.output
  "Output: annotated MP4 video, per-ball trajectory plots, summary plot, CSV."
  (:require [clojure.data.csv :as csv]
            [clojure.java.io  :as io])
  (:import [org.opencv.core Mat Scalar Point Size]
           [org.opencv.imgproc Imgproc]
           [org.opencv.imgcodecs Imgcodecs]
           [org.opencv.videoio VideoWriter]
           [org.jfree.chart ChartFactory ChartUtils]
           [org.jfree.chart.plot XYPlot PlotOrientation]
           [org.jfree.chart.renderer.xy XYLineAndShapeRenderer]
           [org.jfree.data.xy XYSeries XYSeriesCollection]
           [java.io File]
           [java.awt Color BasicStroke]))

;; ---- Color palette for track IDs -----------------------------------------

(def ^:private PALETTE
  [[ 0 255   0]   ; green
   [255   0   0]  ; blue  (BGR)
   [  0   0 255]  ; red
   [255 255   0]  ; cyan
   [  0 165 255]  ; orange
   [255   0 255]  ; magenta
   [  0 255 255]  ; yellow
   [128   0 255]  ; purple
   [255 128   0]  ; sky blue
   [ 50 205  50]  ; lime green
   [  0 128 255]  ; orange-red
   [203 192 255]]) ; pink

(defn- track-color [id]
  (let [[b g r] (nth PALETTE (mod (dec id) (count PALETTE)))]
    (Scalar. b g r)))

(defn- java-color [id]
  (let [[b g r] (nth PALETTE (mod (dec id) (count PALETTE)))]
    (Color. r g b)))

;; ---- Annotated frame output -----------------------------------------------

(defn annotate-frame
  "Draw ellipses, crosshairs, trails, and labels for all active detections.
   Returns annotated copy of frame Mat."
  ([^Mat frame active-tracks frame-index real-time-s]
   (annotate-frame frame active-tracks frame-index real-time-s nil nil))
  ([^Mat frame active-tracks frame-index real-time-s exclusion-rect]
   (annotate-frame frame active-tracks frame-index real-time-s exclusion-rect nil))
  ([^Mat frame active-tracks frame-index real-time-s exclusion-rect tracking-rects]
  (let [out (.clone frame)]
    (when exclusion-rect
      (let [[x1 y1 x2 y2] exclusion-rect]
        (Imgproc/rectangle out (Point. x1 y1) (Point. x2 y2)
                           (Scalar. 0 165 255) 1)))
    (doseq [[x1 y1 x2 y2] tracking-rects]
      (Imgproc/rectangle out (Point. x1 y1) (Point. x2 y2)
                         (Scalar. 0 255 0) 1))
    (doseq [track active-tracks]
      (let [color  (track-color (:id track))
            dets   (:detections track)
            ;; Draw trailing polyline (last 30 positions)
            trail  (take-last 30 (map :center dets))]
        ;; Trail
        (doseq [[p1 p2] (partition 2 1 trail)]
          (Imgproc/line out
            (Point. (first p1) (second p1))
            (Point. (first p2) (second p2))
            color 2))
        ;; Current ellipse + crosshair
        (when-let [last-det (last dets)]
          (let [[cx cy] (:center last-det)
                ellipse  (:ellipse last-det)
                [xi yi]  (:physical last-det)]
            (when ellipse
              (Imgproc/ellipse out ellipse color 2))
            ;; Crosshair
            (Imgproc/line out (Point. (- cx 10) cy) (Point. (+ cx 10) cy) color 1)
            (Imgproc/line out (Point. cx (- cy 10)) (Point. cx (+ cy 10)) color 1)
            ;; Label: position + speed
            (when (and xi yi)
              (let [[vx vy] (or (:velocity-in-s last-det) [0.0 0.0])
                    speed   (Math/sqrt (+ (* vx vx) (* vy vy)))]
                (Imgproc/putText out
                  (format "#%d (%.1f\",%.1f\") %.0f in/s" (:id track) xi yi speed)
                  (Point. (+ cx 12) (- cy 8))
                  Imgproc/FONT_HERSHEY_SIMPLEX 0.5 color 1)))))))
    ;; Frame info overlay
    (Imgproc/putText out
      (format "Frame %d  t=%.3fs" frame-index real-time-s)
      (Point. 10 25) Imgproc/FONT_HERSHEY_SIMPLEX 0.6 (Scalar. 255 255 255) 1)
    out)))

;; ---- Video writer -----------------------------------------------------------

(defn open-writer
  "Open an MP4 VideoWriter. stored-fps is the playback frame rate (30 for slow-mo).
   frame-size is {:width w :height h}."
  [output-dir {:keys [width height]} stored-fps]
  (let [path (str output-dir "/annotated.mp4")
        sz   (Size. width height)
        fps  (double stored-fps)
        try-codec (fn [cc]
                    (let [w (VideoWriter. path (VideoWriter/fourcc
                                                 (nth cc 0) (nth cc 1)
                                                 (nth cc 2) (nth cc 3))
                                          fps sz true)]
                      (when (.isOpened w) w)))]
    (or (try-codec [\m \p \4 \v])
        (try-codec [\a \v \c \1])
        (try-codec [\X \2 \6 \4])
        (throw (ex-info "Cannot open VideoWriter — no working codec found" {:path path})))))

(defn write-frame
  "Write a Mat to an open VideoWriter."
  [^VideoWriter writer ^Mat frame]
  (.write writer frame))

(defn close-writer
  [^VideoWriter writer]
  (.release writer))

;; ---- Polynomial fit -------------------------------------------------------

(defn- poly-fit
  "Fit a polynomial of given degree to (xs, ys). Returns coefficient vector
   [a0 a1 ... ad] such that y ≈ a0 + a1*x + a2*x² + ..."
  [xs ys degree]
  (let [n    (count xs)
        d+1  (inc degree)
        ;; Build Vandermonde matrix
        A    (for [x xs]
               (for [p (range d+1)] (Math/pow x p)))
        ;; Least squares via Apache Commons Math (available via JFreeChart deps)
        ;; Use simple normal equations: (A'A)c = A'y
        ;; For robustness, use org.apache.commons.math3 if available,
        ;; otherwise fall back to a simple implementation
        AT   (apply mapv vector A)          ;; transpose
        ATA  (mapv (fn [row-i]
                     (mapv (fn [row-j]
                             (reduce + (map * row-i row-j)))
                           AT))
                   AT)
        ATy  (mapv (fn [row]
                     (reduce + (map * row ys)))
                   AT)
        ;; Gaussian elimination
        aug  (mapv (fn [row b] (conj (vec row) b)) ATA ATy)
        elim (reduce (fn [mat pivot]
                       (let [scale (nth (nth mat pivot) pivot)]
                         (mapv (fn [i row]
                                 (if (= i pivot)
                                   row
                                   (let [f (/ (nth row pivot) scale)]
                                     (mapv #(- %1 (* f %2)) row (nth mat pivot)))))
                               (range (count mat)) mat)))
                     aug (range d+1))
        ;; After full Gauss-Jordan: diagonal element is the pivot, divide rhs by it
        coeffs (vec (map-indexed (fn [i row] (/ (last row) (nth row i))) elim))]
    coeffs))

(defn- poly-eval [coeffs x]
  (reduce + (map-indexed (fn [i c] (* c (Math/pow x i))) coeffs)))

;; ---- JFreeChart helpers ---------------------------------------------------

(defn- xy-dataset [label xs ys]
  (let [series (XYSeries. label)
        coll   (XYSeriesCollection.)]
    (doseq [[x y] (map vector xs ys)]
      (.add series (double x) (double y)))
    (.addSeries coll series)
    coll))

(defn- save-chart [chart path width height]
  (ChartUtils/saveChartAsPNG (io/file path) chart width height))

;; ---- Per-ball plots -------------------------------------------------------

(defn- parabola-points
  "Compute vacuum-parabola reference points for a track.
   Launch at first detection, fit initial velocity from first few frames."
  [detections]
  (when (>= (count detections) 3)
    (let [t0  (:real-time-s (first detections))
          [x0 y0] (:physical (first detections))
          [x1 y1] (:physical (second detections))
          dt  (- (:real-time-s (second detections)) t0)
          vx0 (/ (- x1 x0) dt)
          vy0 (/ (- y1 y0) dt)
          g   386.0  ;; gravity in in/s²
          ts  (map :real-time-s detections)]
      (map (fn [t]
             (let [dt (- t t0)]
               [(+ x0 (* vx0 dt))
                (+ y0 (* vy0 dt) (* -0.5 g dt dt))]))
           ts))))

(defn plot-ball-trajectory
  "Generate PNG plots for a single ball track: position, velocity, and 2D path."
  [track poly-degree output-dir]
  (let [id      (:id track)
        dets    (filter :physical (:detections track))
        ts      (map :real-time-s dets)
        xs      (map (comp first  :physical) dets)
        ys      (map (comp second :physical) dets)
        vxs     (map (comp first  #(or (:velocity-in-s %) [0.0 0.0])) dets)
        vys     (map (comp second #(or (:velocity-in-s %) [0.0 0.0])) dets)
        speeds  (map (fn [[vx vy]] (Math/sqrt (+ (* vx vx) (* vy vy))))
                     (map :velocity-in-s dets))
        color   (java-color id)
        dir     (doto (io/file output-dir "plots") .mkdirs)]

    ;; x vs time
    (let [ds    (xy-dataset (str "Ball " id) ts xs)
          chart (ChartFactory/createXYLineChart
                  (str "Ball " id " — X Position")
                  "Time (s)" "X (inches)" ds
                  PlotOrientation/VERTICAL true false false)]
      (save-chart chart (str dir "/ball_" id "_x_time.png") 800 400))

    ;; y vs time
    (let [ds    (xy-dataset (str "Ball " id) ts ys)
          chart (ChartFactory/createXYLineChart
                  (str "Ball " id " — Y Position")
                  "Time (s)" "Y (inches)" ds
                  PlotOrientation/VERTICAL true false false)]
      (save-chart chart (str dir "/ball_" id "_y_time.png") 800 400))

    ;; vx and vy vs time
    (let [coll  (XYSeriesCollection.)
          svx   (XYSeries. "Vx")
          svy   (XYSeries. "Vy")
          _     (doseq [[t v] (map vector ts vxs)] (.add svx (double t) (double v)))
          _     (doseq [[t v] (map vector ts vys)] (.add svy (double t) (double v)))
          _     (.addSeries coll svx)
          _     (.addSeries coll svy)
          chart (ChartFactory/createXYLineChart
                  (str "Ball " id " — Velocity Components")
                  "Time (s)" "Velocity (in/s)" coll
                  PlotOrientation/VERTICAL true false false)]
      (save-chart chart (str dir "/ball_" id "_velocity_components.png") 800 400))

    ;; speed (magnitude) vs time
    (let [ds    (xy-dataset (str "Ball " id) ts speeds)
          chart (ChartFactory/createXYLineChart
                  (str "Ball " id " — Speed")
                  "Time (s)" "Speed (in/s)" ds
                  PlotOrientation/VERTICAL true false false)]
      (save-chart chart (str dir "/ball_" id "_speed.png") 800 400))

    ;; 2D spatial path + polynomial fit + vacuum parabola
    (let [coll     (XYSeriesCollection.)
          raw-s    (XYSeries. (str "Ball " id " raw"))
          _        (doseq [[x y] (map vector xs ys)] (.add raw-s (double x) (double y)))
          _        (.addSeries coll raw-s)
          ;; Polynomial fit
          _        (when (>= (count ts) (inc poly-degree))
                     (let [coeffs-x (poly-fit ts xs poly-degree)
                           coeffs-y (poly-fit ts ys poly-degree)
                           fit-s    (XYSeries. "Poly fit")
                           t-min    (apply min ts)
                           t-max    (apply max ts)
                           steps    50]
                       (doseq [i (range (inc steps))]
                         (let [t (+ t-min (* i (/ (- t-max t-min) steps)))]
                           (.add fit-s (double (poly-eval coeffs-x t))
                                       (double (poly-eval coeffs-y t)))))
                       (.addSeries coll fit-s)))
          ;; Vacuum parabola
          _        (when-let [para (parabola-points dets)]
                     (let [para-s (XYSeries. "Vacuum parabola")]
                       (doseq [[x y] para] (.add para-s (double x) (double y)))
                       (.addSeries coll para-s)))
          chart    (ChartFactory/createXYLineChart
                     (str "Ball " id " — 2D Path")
                     "X (inches)" "Y (inches)" coll
                     PlotOrientation/VERTICAL true false false)
          ^XYPlot plot (.getPlot chart)
          rend     (XYLineAndShapeRenderer.)
          _        (.setSeriesPaint rend 0 color)
          _        (.setSeriesStroke rend 0 (BasicStroke. 2.0))
          _        (.setSeriesPaint rend 1 Color/GRAY)
          _        (.setSeriesStroke rend 1 (BasicStroke. 1.5))
          _        (.setSeriesPaint rend 2 Color/LIGHT_GRAY)
          _        (.setSeriesStroke rend 2 (java.awt.BasicStroke.
                                              1.0 BasicStroke/CAP_BUTT
                                              BasicStroke/JOIN_MITER 10.0
                                              (float-array [5.0 5.0]) 0.0))]
      (.setRenderer plot rend)
      (save-chart chart (str dir "/ball_" id "_2d_path.png") 800 600))))

;; ---- Summary plot ---------------------------------------------------------

(defn plot-summary
  "Overlay all ball 2D paths in one chart."
  [tracks output-dir]
  (let [coll  (XYSeriesCollection.)
        dir   (doto (io/file output-dir "plots") .mkdirs)]
    (doseq [track tracks]
      (let [dets  (filter :physical (:detections track))
            s     (XYSeries. (str "Ball " (:id track)))]
        (doseq [[x y] (map :physical dets)]
          (.add s (double x) (double y)))
        (.addSeries coll s)))
    (let [chart (ChartFactory/createXYLineChart
                  "All Ball Trajectories"
                  "X (inches)" "Y (inches)" coll
                  PlotOrientation/VERTICAL true false false)]
      (save-chart chart (str dir "/summary.png") 1000 700))))

;; ---- CSV ------------------------------------------------------------------

(defn write-csv
  "Write all detections across all tracks to a single CSV file."
  [tracks output-dir]
  (let [path (str output-dir "/detections.csv")
        rows (for [track  tracks
                   det    (filter :physical (:detections track))]
               (let [[vx vy] (or (:velocity-in-s det) [0.0 0.0])
                     speed   (Math/sqrt (+ (* vx vx) (* vy vy)))]
                 [(:frame det)
                  (:real-time-s det)
                  (:id track)
                  (format "%.2f" (first  (:center det)))
                  (format "%.2f" (second (:center det)))
                  (format "%.2f" (first  (:physical det)))
                  (format "%.2f" (second (:physical det)))
                  (format "%.2f" vx)
                  (format "%.2f" vy)
                  (format "%.2f" speed)
                  (format "%.1f" (or (:angle-deg det) 0.0))
                  (format "%.1f" (or (:major-axis det) 0.0))
                  (format "%.1f" (or (:minor-axis det) 0.0))]))]
    (with-open [w (io/writer path)]
      (csv/write-csv w
        (cons ["frame" "real_time_s" "ball_id"
               "x_px" "y_px" "x_in" "y_in"
               "vx_in_s" "vy_in_s" "speed_in_s"
               "ellipse_angle_deg" "major_px" "minor_px"]
              rows)))))
