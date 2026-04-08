(ns trajec.setup
  "Interactive setup: origin selection, scale calibration, HSV tuning.
   Uses Swing for reliable mouse interaction on macOS."
  (:require [clojure.edn          :as edn]
            [clojure.java.io      :as io]
            [trajec.detection     :as det]
            [trajec.registration  :as reg])
  (:import [org.opencv.core Mat Point Scalar]
           [org.opencv.imgproc Imgproc]
           [org.opencv.videoio VideoCapture Videoio]
           [java.awt Color Dimension Graphics2D RenderingHints BorderLayout]
           [java.awt.image BufferedImage]
           [java.awt.event MouseAdapter MouseEvent]
           [javax.swing JFrame JPanel JLabel JButton JSlider BoxLayout
            SwingUtilities JOptionPane]))

(def SETUP-FILE "trajec.edn")
(def BALL-DIAMETER-IN 6.0)

;; ---- Config persistence ---------------------------------------------------

(defn save-config [config output-dir]
  (let [path (str output-dir "/" SETUP-FILE)]
    (spit path (pr-str config))
    (println "Setup saved to" path)
    config))

(defn load-config [output-dir]
  (let [path (io/file output-dir SETUP-FILE)]
    (when (.exists path)
      (edn/read-string (slurp path)))))

;; ---- Mat → BufferedImage conversion --------------------------------------

(defn mat->buffered-image
  "Convert an OpenCV BGR Mat to a java.awt.image.BufferedImage."
  [^Mat mat]
  (let [w    (.cols mat)
        h    (.rows mat)
        buf  (BufferedImage. w h BufferedImage/TYPE_3BYTE_BGR)
        data (byte-array (* w h 3))]
    (.get mat 0 0 data)
    (.. buf getRaster (setDataElements 0 0 w h data))
    buf))

;; ---- Scaled image panel --------------------------------------------------

(defn- make-image-panel
  "JPanel that paints a BufferedImage scaled to fit while maintaining aspect ratio."
  [img-atom]
  (proxy [JPanel] []
    (paintComponent [^Graphics2D g]
      (proxy-super paintComponent g)
      (when-let [img @img-atom]
        (let [pw   (.getWidth this)
              ph   (.getHeight this)
              iw   (.getWidth img)
              ih   (.getHeight img)
              scale (min (/ pw (double iw)) (/ ph (double ih)))
              sw   (int (* iw scale))
              sh   (int (* ih scale))
              ox   (int (/ (- pw sw) 2))
              oy   (int (/ (- ph sh) 2))]
          (.setRenderingHint g RenderingHints/KEY_INTERPOLATION
                               RenderingHints/VALUE_INTERPOLATION_BILINEAR)
          (.drawImage g img ox oy sw sh nil)
          ;; Store transform info in the panel for click coordinate conversion
          (.putClientProperty this "img-scale" scale)
          (.putClientProperty this "img-ox" ox)
          (.putClientProperty this "img-oy" oy))))))

(defn- panel->img-coords
  "Convert panel pixel (px,py) to image pixel (ix,iy)."
  [^JPanel panel px py]
  (let [scale (or (.getClientProperty panel "img-scale") 1.0)
        ox    (or (.getClientProperty panel "img-ox") 0)
        oy    (or (.getClientProperty panel "img-oy") 0)]
    [(int (/ (- px ox) scale))
     (int (/ (- py oy) scale))]))

;; ---- Step 1: Reference frame & origin selection --------------------------

(defn select-origin
  "GUI window: user navigates frames, then clicks the ground point below launch.
   Returns {:ref-frame-index n :origin-px [x y] :ref-mat Mat}"
  [^VideoCapture cap total-frames]
  (println "\n=== Step 1: Select reference frame and origin ===")

  (let [result     (promise)
        frame-idx  (atom 0)
        click-pt   (atom nil)
        img-atom   (atom nil)
        panel      (make-image-panel img-atom)

        load-frame (fn [idx]
                     (.set cap Videoio/CAP_PROP_POS_FRAMES (double idx))
                     (let [m (Mat.)]
                       (when (.read cap m) m)))

        refresh!   (fn []
                     (when-let [m (load-frame @frame-idx)]
                       (let [disp (.clone m)]
                         (when-let [[cx cy] @click-pt]
                           (Imgproc/circle disp (Point. cx cy) 12 (Scalar. 0 255 0) 2)
                           (Imgproc/line disp (Point. (- cx 18) cy) (Point. (+ cx 18) cy) (Scalar. 0 255 0) 1)
                           (Imgproc/line disp (Point. cx (- cy 18)) (Point. cx (+ cy 18)) (Scalar. 0 255 0) 1))
                         (reset! img-atom (mat->buffered-image disp))
                         (.repaint panel))))

        frame      (JFrame. "trajec — Step 1: Select Origin")
        status     (JLabel. "Navigate to a clean reference frame, then click the ground point below the robot launch position.")
        prev-btn   (JButton. "< Prev")
        next-btn   (JButton. "Next >")
        confirm-btn (JButton. "Confirm Origin")]

    (.setPreferredSize panel (Dimension. 960 540))
    (.setBackground panel Color/BLACK)

    ;; Mouse click: record image-space coordinate
    (.addMouseListener panel
      (proxy [MouseAdapter] []
        (mouseClicked [^MouseEvent e]
          (let [[ix iy] (panel->img-coords panel (.getX e) (.getY e))]
            (reset! click-pt [ix iy])
            (refresh!)))))

    (.addActionListener prev-btn
      (reify java.awt.event.ActionListener
        (actionPerformed [_ _]
          (swap! frame-idx #(max 0 (dec %)))
          (.setText status (str "Frame " @frame-idx "/" (dec total-frames)))
          (refresh!))))

    (.addActionListener next-btn
      (reify java.awt.event.ActionListener
        (actionPerformed [_ _]
          (swap! frame-idx #(min (dec total-frames) (inc %)))
          (.setText status (str "Frame " @frame-idx "/" (dec total-frames)))
          (refresh!))))

    (.addActionListener confirm-btn
      (reify java.awt.event.ActionListener
        (actionPerformed [_ _]
          (if (nil? @click-pt)
            (JOptionPane/showMessageDialog frame "Please click the origin point first.")
            (let [ref-mat (load-frame @frame-idx)]
              (.dispose frame)
              (deliver result {:ref-frame-index @frame-idx
                               :origin-px       @click-pt
                               :ref-mat         ref-mat}))))))

    (let [btn-panel (doto (javax.swing.JPanel.)
                      (.add prev-btn) (.add next-btn) (.add confirm-btn))]
      (doto frame
        (.setLayout (BorderLayout.))
        (.add panel BorderLayout/CENTER)
        (.add status BorderLayout/NORTH)
        (.add btn-panel BorderLayout/SOUTH)
        (.setDefaultCloseOperation JFrame/DO_NOTHING_ON_CLOSE)
        (.pack)
        (.setVisible true)))

    (refresh!)
    @result))  ; blocks until confirm clicked

;; ---- Step 1b: Registration reference points --------------------------------

(defn select-registration-points
  "GUI: user clicks stationary scene features used for frame registration.
   At least 4 points needed; more improves robustness.
   Returns vector of [x y], or [] if skipped."
  [ref-mat]
  (println "\n=== Step 1b: Select registration reference points ===")
  (println "  Click stationary objects (walls, floor, robot body, markings).")
  (println "  These points are tracked across frames to stabilise the camera.")
  (println "  Need at least 4 — more is better. Close window or Done to skip.")

  (let [points   (atom [])
        latch    (java.util.concurrent.CountDownLatch. 1)
        img-atom (atom (mat->buffered-image ref-mat))
        panel    (make-image-panel img-atom)
        frame    (JFrame. "trajec — Step 1b: Registration Points  (click stationary objects)")
        status   (JLabel. "Click stationary features. Need ≥ 4.")
        undo-btn (JButton. "Undo Last")
        done-btn (JButton. "Done")]

    (.setPreferredSize panel (Dimension. 960 540))

    (letfn [(redraw []
              (let [disp (.clone ref-mat)]
                (doseq [[i [x y]] (map-indexed vector @points)]
                  (Imgproc/circle disp (Point. x y) 8 (Scalar. 0 200 255) 2)
                  (Imgproc/putText disp (str (inc i)) (Point. (+ x 10) (- y 6))
                                   Imgproc/FONT_HERSHEY_SIMPLEX 0.5 (Scalar. 0 200 255) 1))
                (reset! img-atom (mat->buffered-image disp))
                (.repaint panel)))]

      (.addMouseListener panel
        (proxy [MouseAdapter] []
          (mouseClicked [^MouseEvent e]
            (let [[ix iy] (panel->img-coords panel (.getX e) (.getY e))]
              (swap! points conj [ix iy])
              (.setText status (format "%d point(s). Click more or Done." (count @points)))
              (redraw)))))

      (.addActionListener undo-btn
        (reify java.awt.event.ActionListener
          (actionPerformed [_ _]
            (swap! points #(if (empty? %) % (vec (butlast %))))
            (.setText status (format "%d point(s)." (count @points)))
            (redraw))))

      (.addActionListener done-btn
        (reify java.awt.event.ActionListener
          (actionPerformed [_ _] (.dispose frame))))

      (.addWindowListener frame
        (proxy [java.awt.event.WindowAdapter] []
          (windowClosed [_] (.countDown latch))))

      (let [btn-panel (doto (javax.swing.JPanel.) (.add undo-btn) (.add done-btn))]
        (doto frame
          (.setLayout (BorderLayout.))
          (.add panel BorderLayout/CENTER)
          (.add status BorderLayout/NORTH)
          (.add btn-panel BorderLayout/SOUTH)
          (.setDefaultCloseOperation JFrame/DISPOSE_ON_CLOSE)
          (.pack)
          (.setVisible true)))

      (.await latch)

      (let [result @points]
        (if (< (count result) 4)
          (println (format "  %d point(s) selected — registration will be skipped." (count result)))
          (println (format "  %d registration point(s) selected." (count result))))
        result))))

;; ---- Step 2: Scale calibration -------------------------------------------

(defn- median [coll]
  (let [sorted (sort coll)
        n      (count sorted)
        mid    (quot n 2)]
    (if (odd? n)
      (nth sorted mid)
      (/ (+ (nth sorted (dec mid)) (nth sorted mid)) 2.0))))

(defn calibrate-scale
  "Scans ALL frames, collects every detected ellipse minor axis, and uses
   the median to estimate px-per-in. Shows a summary GUI to confirm.
   Returns scalar or nil (falls back to manual)."
  [^VideoCapture cap total-frames hsv-params]
  (println "\n=== Step 2: Scale calibration (scanning all frames) ===")
  (let [minors (loop [idx 0 acc []]
                 (if (>= idx total-frames)
                   acc
                   (let [frame (Mat.)
                         ok    (.read cap frame)]
                     (when (zero? (mod idx 30))
                       (print (format "\r  Scanning frame %d / %d..." idx total-frames))
                       (flush))
                     (if ok
                       (let [found (det/find-ellipses-unconstrained frame hsv-params)]
                         (recur (inc idx) (into acc (map :minor-axis found))))
                       (recur (inc idx) acc)))))]
    (println (format "\r  Scan complete. Found %d ellipse measurements.      " (count minors)))
    (if (empty? minors)
      (do (println "  No ellipses found — falling back to manual.") nil)
      (let [med-minor (median minors)
            px-per-in (/ med-minor BALL-DIAMETER-IN)
            result    (promise)
            win       (JFrame. "trajec — Step 2: Scale calibration")
            label     (JLabel.
                        (format "<html><b>%d</b> ellipse measurements across all frames.<br>Minor axis range: %.0f – %.0f px<br>Median = <b>%.1f px</b> → <b>%.2f px/in</b><br><br>Accept, or click Manual to pick two points on a ball.</html>"
                          (count minors)
                          (double (apply min minors)) (double (apply max minors))
                          med-minor px-per-in))
            accept    (JButton. "Accept")
            manual    (JButton. "Manual…")]
        (.setBorder label (javax.swing.BorderFactory/createEmptyBorder 12 16 8 16))
        (.addActionListener accept
          (reify java.awt.event.ActionListener
            (actionPerformed [_ _] (.dispose win) (deliver result px-per-in))))
        (.addActionListener manual
          (reify java.awt.event.ActionListener
            (actionPerformed [_ _] (.dispose win) (deliver result nil))))
        (.addWindowListener win
          (proxy [java.awt.event.WindowAdapter] []
            (windowClosed [_] (when-not (realized? result) (deliver result nil)))))
        (let [btn-panel (doto (javax.swing.JPanel.) (.add accept) (.add manual))]
          (doto win
            (.setLayout (BorderLayout.))
            (.add label BorderLayout/CENTER)
            (.add btn-panel BorderLayout/SOUTH)
            (.setDefaultCloseOperation JFrame/DISPOSE_ON_CLOSE)
            (.pack)
            (.setVisible true)))
        (let [r @result]
          (when r (println (format "  Accepted: %.2f px/in (median minor=%.1fpx, n=%d)"
                                   r med-minor (count minors))))
          r)))))

(defn calibrate-scale-manual
  "Manual two-click calibration fallback."
  [ref-mat]
  (let [result    (promise)
        clicks    (atom [])
        img-atom  (atom (mat->buffered-image ref-mat))
        panel     (make-image-panel img-atom)
        frame     (JFrame. "trajec — Step 2: Click two opposite ball edges")
        status    (JLabel. "Click two points on opposite edges of a ball (diameter = 6\").")]

    (.setPreferredSize panel (Dimension. 960 540))
    (.setBackground panel Color/BLACK)

    (.addMouseListener panel
      (proxy [MouseAdapter] []
        (mouseClicked [^MouseEvent e]
          (when (< (count @clicks) 2)
            (let [[ix iy] (panel->img-coords panel (.getX e) (.getY e))
                  disp    (.clone ref-mat)]
              (swap! clicks conj [ix iy])
              (doseq [[cx cy] @clicks]
                (Imgproc/circle disp (Point. cx cy) 6 (Scalar. 0 0 255) -1))
              (when (= 2 (count @clicks))
                (let [[p1 p2] @clicks
                      d (Math/sqrt (+ (Math/pow (- (first p2) (first p1)) 2.0)
                                      (Math/pow (- (second p2) (second p1)) 2.0)))]
                  (Imgproc/line disp (Point. (first p1) (second p1))
                                     (Point. (first p2) (second p2))
                                     (Scalar. 0 255 0) 2)
                  (.setText status (format "Measured %.1f px / 6 in = %.2f px/in  —  close window to confirm" d (/ d BALL-DIAMETER-IN)))))
              (reset! img-atom (mat->buffered-image disp))
              (.repaint panel))))))

    (doto frame
      (.setLayout (BorderLayout.))
      (.add panel BorderLayout/CENTER)
      (.add status BorderLayout/SOUTH)
      (.setDefaultCloseOperation JFrame/DISPOSE_ON_CLOSE)
      (.pack)
      (.setVisible true))

    ;; Wait for window close
    (.addWindowListener frame
      (proxy [java.awt.event.WindowAdapter] []
        (windowClosed [_]
          (let [[p1 p2] @clicks]
            (if (= 2 (count @clicks))
              (let [d (Math/sqrt (+ (Math/pow (- (first p2) (first p1)) 2.0)
                                    (Math/pow (- (second p2) (second p1)) 2.0)))]
                (deliver result (/ d BALL-DIAMETER-IN)))
              (deliver result nil))))))
    @result))

;; ---- Step 3: HSV threshold tuning ----------------------------------------

(defn tune-hsv
  "Swing window with frame navigation + HSV sliders.
   User navigates to a frame where the ball is clearly visible, then tunes.
   Returns {:hsv-params ... :cal-mat <the frame used for calibration>}."
  [^VideoCapture cap total-frames initial-hsv]
  (println "\n=== Step 3: Tune HSV thresholds ===")
  (println "  Navigate to a frame where the ball is in flight, then tune sliders.")

  (let [result    (promise)
        params    (atom initial-hsv)
        frame-idx (atom 0)
        cur-mat   (atom nil)
        img-atom  (atom nil)

        load-mat! (fn [idx]
                    (.set cap Videoio/CAP_PROP_POS_FRAMES (double idx))
                    (let [m (Mat.)]
                      (when (.read cap m)
                        (reset! cur-mat m))))

        refresh!  (fn []
                    (when-let [m @cur-mat]
                      (let [p        @params
                            mask     (det/detection-mask-preview m p)
                            ;; Right panel: original frame with ellipses coloured by
                            ;; eccentricity acceptance (green = pass, red = fail)
                            overlay  (.clone m)
                            ecc-min  (/ (double (or (:ecc-min-pct p) 0))  100.0)
                            ecc-max  (/ (double (or (:ecc-max-pct p) 80)) 100.0)
                            ellipses (det/find-ellipses-unconstrained m p)
                            _        (doseq [{:keys [ellipse minor-axis major-axis]} ellipses]
                                       (let [ecc   (Math/sqrt (max 0.0 (- 1.0 (Math/pow
                                                                                 (/ minor-axis major-axis) 2.0))))
                                             color (if (<= ecc-min ecc ecc-max)
                                                     (Scalar. 0 255 0)    ; green = accepted
                                                     (Scalar. 0 0 255))]  ; red = rejected
                                         (org.opencv.imgproc.Imgproc/ellipse overlay ellipse color 2)))
                            combined (Mat.)
                            _        (org.opencv.core.Core/hconcat
                                       (java.util.Arrays/asList (into-array Mat [overlay mask]))
                                       combined)]
                        (reset! img-atom (mat->buffered-image combined)))))

        panel       (make-image-panel img-atom)
        win         (JFrame. "trajec — Step 3: HSV Thresholds  (navigate to a frame with the ball)")
        status      (JLabel. (str "Frame 0 / " (dec total-frames)))
        prev-btn    (JButton. "< Prev")
        next-btn    (JButton. "Next >")
        prev10-btn  (JButton. "<< -10")
        next10-btn  (JButton. "+10 >>")
        confirm-btn (JButton. "Confirm")

        step! (fn [delta]
                (swap! frame-idx #(max 0 (min (dec total-frames) (+ % delta))))
                (.setText status (str "Frame " @frame-idx " / " (dec total-frames)))
                (load-mat! @frame-idx)
                (refresh!)
                (.repaint panel))

        make-slider
        (fn [k lbl mn mx]
          (let [s (JSlider. JSlider/HORIZONTAL mn mx (int (get @params k)))]
            (.setMajorTickSpacing s (int (/ (- mx mn) 4)))
            (.setPaintTicks s true)
            (.setPaintLabels s true)
            (.addChangeListener s
              (reify javax.swing.event.ChangeListener
                (stateChanged [_ _]
                  (swap! params assoc k (.getValue s))
                  (refresh!)
                  (.repaint panel))))
            (let [p (javax.swing.JPanel.)]
              (.setLayout p (BorderLayout.))
              (.add p (JLabel. (str lbl "  ")) BorderLayout/WEST)
              (.add p s BorderLayout/CENTER)
              p)))]

    (.setPreferredSize panel (Dimension. 1200 338))
    (.setBackground panel Color/BLACK)

    (doseq [[btn delta] [[prev10-btn -10] [prev-btn -1] [next-btn 1] [next10-btn 10]]]
      (.addActionListener btn
        (reify java.awt.event.ActionListener
          (actionPerformed [_ _] (step! delta)))))

    (.addActionListener confirm-btn
      (reify java.awt.event.ActionListener
        (actionPerformed [_ _]
          (.dispose win)
          (deliver result {:hsv-params @params :cal-mat @cur-mat}))))

    (let [nav      (doto (javax.swing.JPanel.)
                     (.add prev10-btn) (.add prev-btn)
                     (.add status)
                     (.add next-btn) (.add next10-btn)
                     (.add confirm-btn))
          controls (javax.swing.JPanel.)]
      (.setLayout controls (BoxLayout. controls BoxLayout/Y_AXIS))
      (doseq [[k lbl mn mx] [[:h-min "H min"          0 180]
                              [:h-max "H max"          0 180]
                              [:s-min "S min"          0 255]
                              [:s-max "S max"          0 255]
                              [:v-min "V min"          0 255]
                              [:v-max "V max"          0 255]
                              [:size-tolerance "Size ±%"  5   50]
                              [:ecc-min-pct    "Ecc min %" 0  100]
                              [:ecc-max-pct    "Ecc max %" 0  100]]]
        (.add controls (make-slider k lbl mn mx)))
      (.add controls nav)

      (doto win
        (.setLayout (BorderLayout.))
        (.add panel BorderLayout/CENTER)
        (.add controls BorderLayout/SOUTH)
        (.setDefaultCloseOperation JFrame/DO_NOTHING_ON_CLOSE)
        (.pack)
        (.setVisible true)))

    (load-mat! 0)
    (refresh!)
    (.repaint panel)
    @result))

;; ---- Step 4: Shooter exclusion zone --------------------------------------

(defn select-exclusion-zone
  "GUI: user clicks two corners of a rectangle around the shooter exit.
   Detections inside this zone are ignored until the ball clears it.
   Returns [x1 y1 x2 y2] in image coordinates, or nil if skipped."
  [ref-mat]
  (println "\n=== Step 4: Define shooter exclusion zone ===")
  (println "  Click two corners of a rectangle around the shooter.")
  (println "  Close the window without clicking to skip.")

  (let [result   (promise)
        clicks   (atom [])
        img-atom (atom (mat->buffered-image ref-mat))
        panel    (make-image-panel img-atom)
        frame    (JFrame. "trajec — Step 4: Draw Exclusion Rectangle (click 2 corners)")
        status   (JLabel. "Click top-left corner of the shooter zone.")
        skip-btn (JButton. "Skip (no exclusion zone)")
        done-btn (JButton. "Confirm Rectangle")]

    (.setPreferredSize panel (Dimension. 960 540))
    (.setBackground panel Color/BLACK)
    (.setEnabled done-btn false)

    (.addMouseListener panel
      (proxy [MouseAdapter] []
        (mouseClicked [^MouseEvent e]
          (when (< (count @clicks) 2)
            (let [[ix iy] (panel->img-coords panel (.getX e) (.getY e))
                  disp    (.clone ref-mat)]
              (swap! clicks conj [ix iy])
              ;; Draw clicked points and rectangle preview
              (doseq [[cx cy] @clicks]
                (Imgproc/circle disp (Point. cx cy) 6 (Scalar. 0 165 255) -1))
              (when (= 2 (count @clicks))
                (let [[p1 p2] @clicks
                      x1 (min (first p1) (first p2))
                      y1 (min (second p1) (second p2))
                      x2 (max (first p1) (first p2))
                      y2 (max (second p1) (second p2))]
                  (Imgproc/rectangle disp (Point. x1 y1) (Point. x2 y2)
                                     (Scalar. 0 165 255) 2)
                  (.setText status "Rectangle drawn. Confirm or click again to redo.")
                  (.setEnabled done-btn true))
                (when (= 1 (count @clicks))
                  (.setText status "Click bottom-right corner.")))
              (reset! img-atom (mat->buffered-image disp))
              (.repaint panel))))))

    (.addActionListener skip-btn
      (reify java.awt.event.ActionListener
        (actionPerformed [_ _]
          (.dispose frame)
          (deliver result nil))))

    (.addActionListener done-btn
      (reify java.awt.event.ActionListener
        (actionPerformed [_ _]
          (let [[p1 p2] @clicks
                x1 (min (first p1) (first p2))
                y1 (min (second p1) (second p2))
                x2 (max (first p1) (first p2))
                y2 (max (second p1) (second p2))]
            (.dispose frame)
            (deliver result [x1 y1 x2 y2])))))

    (.addWindowListener frame
      (proxy [java.awt.event.WindowAdapter] []
        (windowClosed [_]
          (when-not (realized? result)
            (deliver result nil)))))

    (let [btn-panel (doto (javax.swing.JPanel.)
                      (.add skip-btn) (.add done-btn))]
      (doto frame
        (.setLayout (BorderLayout.))
        (.add panel BorderLayout/CENTER)
        (.add status BorderLayout/NORTH)
        (.add btn-panel BorderLayout/SOUTH)
        (.setDefaultCloseOperation JFrame/DISPOSE_ON_CLOSE)
        (.pack)
        (.setVisible true)))

    @result))

;; ---- Step 5: Tracking zones -----------------------------------------------

(defn select-tracking-zones
  "GUI: user clicks pairs of corners to define tracking zones.
   Each 2nd click immediately commits that zone (shown in green).
   Click 'Undo Last' to remove the most recent zone.
   Click 'Done' (or close window) when finished.
   Returns vector of [x1 y1 x2 y2], or [] for whole frame."
  [ref-mat]
  (println "\n=== Step 5: Define tracking zones (optional) ===")
  (println "  Click two corners to define each zone — committed on the 2nd click.")
  (println "  Leave empty (just click Done) to track the whole frame.")

  (let [zones    (atom [])
        corner1  (atom nil)   ; first corner of in-progress rect, or nil
        latch    (java.util.concurrent.CountDownLatch. 1)
        img-atom (atom (mat->buffered-image ref-mat))
        panel    (make-image-panel img-atom)
        frame    (JFrame. "trajec — Step 5: Tracking Zones  (click pairs of corners)")
        status   (JLabel. "Click first corner of a zone.")
        undo-btn (JButton. "Undo Last")
        done-btn (JButton. "Done")]

    (.setPreferredSize panel (Dimension. 960 540))

    (letfn [(redraw []
              (let [disp (.clone ref-mat)]
                (doseq [[x1 y1 x2 y2] @zones]
                  (Imgproc/rectangle disp (Point. x1 y1) (Point. x2 y2)
                                     (Scalar. 0 200 0) 2))
                (when-let [[cx cy] @corner1]
                  (Imgproc/circle disp (Point. cx cy) 6 (Scalar. 0 220 220) -1))
                (reset! img-atom (mat->buffered-image disp))
                (.repaint panel)))]

      (.addMouseListener panel
        (proxy [MouseAdapter] []
          (mouseClicked [^MouseEvent e]
            (let [[ix iy] (panel->img-coords panel (.getX e) (.getY e))]
              (if-let [[ax ay] @corner1]
                ;; Second click — commit the zone
                (let [x1 (min ax ix) y1 (min ay iy)
                      x2 (max ax ix) y2 (max ay iy)]
                  (swap! zones conj [x1 y1 x2 y2])
                  (reset! corner1 nil)
                  (.setText status (format "%d zone(s). Click first corner of next zone, or Done."
                                           (count @zones))))
                ;; First click — record corner
                (do (reset! corner1 [ix iy])
                    (.setText status "Click second corner.")))
              (redraw)))))

      (.addActionListener undo-btn
        (reify java.awt.event.ActionListener
          (actionPerformed [_ _]
            (reset! corner1 nil)
            (swap! zones #(if (empty? %) % (vec (butlast %))))
            (.setText status (format "%d zone(s). Click first corner, or Done." (count @zones)))
            (redraw))))

      (.addActionListener done-btn
        (reify java.awt.event.ActionListener
          (actionPerformed [_ _] (.dispose frame))))

      (.addWindowListener frame
        (proxy [java.awt.event.WindowAdapter] []
          (windowClosed [_] (.countDown latch))))

      (let [btn-panel (doto (javax.swing.JPanel.)
                        (.add undo-btn) (.add done-btn))]
        (doto frame
          (.setLayout (BorderLayout.))
          (.add panel BorderLayout/CENTER)
          (.add status BorderLayout/NORTH)
          (.add btn-panel BorderLayout/SOUTH)
          (.setDefaultCloseOperation JFrame/DISPOSE_ON_CLOSE)
          (.pack)
          (.setVisible true)))

      (.await latch)

      (let [result @zones]
        (if (empty? result)
          (println "  No tracking zones — whole frame will be tracked.")
          (println (format "  %d tracking zone(s) defined." (count result))))
        result))))

;; ---- Step 1c: Registration tracking verification -------------------------

(defn verify-registration-tracking
  "Scrubbing GUI to verify LK tracking quality and registration result.
   Left panel: original frame with numbered point overlays.
     green  = tracked, displacement < 5 px from previous frame
     orange = displacement 5–15 px
     red    = displacement > 15 px (jumped)
     gray   = lost
   Right panel: the warped (registered) frame.
   A trail shows the last 30 positions of each point."
  [^org.opencv.videoio.VideoCapture cap total-frames tracking-data ref-points ref-mat frame-size]
  (println "\n=== Step 1c: Verify registration tracking ===")
  (println "  Left = original with point overlays.  Right = registered (warped) frame.")
  (println "  Green=smooth  orange=moderate  red=jump  gray=lost.")

  (let [n-pts      (count ref-points)
        n-frames   (count tracking-data)
        trail-len  30
        registrar  (reg/make-registrar ref-mat frame-size)
        frame-idx  (atom 0)
        img-atom   (atom nil)
        latch      (java.util.concurrent.CountDownLatch. 1)
        panel      (make-image-panel img-atom)
        win        (JFrame. "trajec — Step 1c: Verify Registration Tracking")
        status     (JLabel. "Scrub to inspect tracking quality.")
        slider     (JSlider. JSlider/HORIZONTAL 0 (dec n-frames) 0)
        prev-btn   (JButton. "< Prev")
        next-btn   (JButton. "Next >")
        done-btn   (JButton. "Done")

        ;; Precompute per-frame per-point displacement from previous frame
        disps
        (mapv (fn [i]
                (if (zero? i)
                  (vec (repeat n-pts 0.0))
                  (let [prev (:positions (nth tracking-data (dec i)))
                        curr (:positions (nth tracking-data i))]
                    (mapv (fn [p c]
                            (if (or (nil? p) (nil? c))
                              Double/MAX_VALUE
                              (let [[x1 y1] p [x2 y2] c]
                                (Math/sqrt (+ (* (- x2 x1) (- x2 x1))
                                             (* (- y2 y1) (- y2 y1)))))))
                          prev curr))))
              (range n-frames))

        load-frame! (fn [idx]
                      (.set cap org.opencv.videoio.Videoio/CAP_PROP_POS_FRAMES (double idx))
                      (let [m (Mat.)] (when (.read cap m) m)))

        pt-color (fn [disp-px]
                   (cond
                     (= disp-px Double/MAX_VALUE) (Scalar. 128 128 128)
                     (> disp-px 15.0)             (Scalar. 0   0   255)
                     (> disp-px  5.0)             (Scalar. 0  165  255)
                     :else                        (Scalar. 0  255    0)))

        refresh! (fn []
                   (let [idx (int @frame-idx)]
                     (when-let [m (load-frame! idx)]
                       (let [overlay   (.clone m)
                             warped    (registrar m)
                             cur-pts   (:positions (nth tracking-data idx))
                             cur-disps (nth disps idx)
                             t-start   (max 0 (- idx trail-len))]

                         ;; Draw trails on original
                         (doseq [pt-i (range n-pts)]
                           (doseq [f (range (inc t-start) (inc idx))]
                             (let [p1 (nth (:positions (nth tracking-data (dec f))) pt-i)
                                   p2 (nth (:positions (nth tracking-data f)) pt-i)]
                               (when (and p1 p2)
                                 (Imgproc/line overlay
                                               (Point. (first p1) (second p1))
                                               (Point. (first p2) (second p2))
                                               (Scalar. 200 200 200) 1)))))

                         ;; Draw current point positions on original
                         (doseq [pt-i (range n-pts)]
                           (let [pos    (nth cur-pts pt-i)
                                 d      (nth cur-disps pt-i)
                                 color  (pt-color d)
                                 draw-p (or pos (nth ref-points pt-i))]
                             (Imgproc/circle overlay (Point. (first draw-p) (second draw-p))
                                             8 color 2)
                             (Imgproc/putText overlay (str (inc pt-i))
                                             (Point. (+ (first draw-p) 10)
                                                     (- (second draw-p) 6))
                                             Imgproc/FONT_HERSHEY_SIMPLEX 0.5 color 1)))

                         ;; Side-by-side: original+overlay | warped
                         (let [combined  (Mat.)
                               _         (org.opencv.core.Core/hconcat
                                           (java.util.Arrays/asList
                                             (into-array Mat [overlay warped]))
                                           combined)
                               finite-ds  (filter #(< % Double/MAX_VALUE) cur-disps)
                               max-d      (if (seq finite-ds) (apply max finite-ds) 0.0)
                               lost-count (count (filter nil? cur-pts))]
                           (.setText status
                             (format "Frame %d / %d  —  max jump: %.1f px  —  lost: %d / %d  (left=original  right=registered)"
                                     idx (dec n-frames) max-d lost-count n-pts))
                           (reset! img-atom (mat->buffered-image combined))
                           (.repaint panel))))))

        go-to! (fn [idx]
                 (reset! frame-idx (max 0 (min (dec n-frames) idx)))
                 (.setValue slider @frame-idx)
                 (refresh!))]

    (.setPreferredSize panel (Dimension. 1920 540))
    (.setBackground panel Color/BLACK)

    ;; Slider: update on release only (seeking video is slow)
    (.addChangeListener slider
      (reify javax.swing.event.ChangeListener
        (stateChanged [_ _]
          (when-not (.getValueIsAdjusting slider)
            (go-to! (.getValue slider))))))

    (.addMouseListener slider
      (proxy [MouseAdapter] []
        (mouseReleased [_] (go-to! (.getValue slider)))))

    (doseq [[btn delta] [[prev-btn -1] [next-btn 1]]]
      (.addActionListener btn
        (reify java.awt.event.ActionListener
          (actionPerformed [_ _] (go-to! (+ @frame-idx delta))))))

    (.addActionListener done-btn
      (reify java.awt.event.ActionListener
        (actionPerformed [_ _] (.dispose win))))

    (.addWindowListener win
      (proxy [java.awt.event.WindowAdapter] []
        (windowClosed [_] (.countDown latch))))

    (let [nav-panel (doto (javax.swing.JPanel.)
                      (.add prev-btn) (.add next-btn) (.add done-btn))
          south     (doto (javax.swing.JPanel.)
                      (.setLayout (BorderLayout.))
                      (.add slider BorderLayout/CENTER)
                      (.add nav-panel BorderLayout/EAST))]
      (doto win
        (.setLayout (BorderLayout.))
        (.add panel BorderLayout/CENTER)
        (.add status BorderLayout/NORTH)
        (.add south BorderLayout/SOUTH)
        (.setDefaultCloseOperation JFrame/DISPOSE_ON_CLOSE)
        (.pack)
        (.setVisible true)))

    (refresh!)
    (.await latch)))

;; ---- Top-level entry point -----------------------------------------------

(defn run-setup
  "Run full interactive setup. Returns config map."
  [^VideoCapture cap total-frames output-dir]
  ;; Set a cleaner look and feel if available
  (try
    (javax.swing.UIManager/setLookAndFeel
      "javax.swing.plaf.nimbus.NimbusLookAndFeel")
    (catch Exception _
      (javax.swing.UIManager/setLookAndFeel
        (javax.swing.UIManager/getSystemLookAndFeelClassName))))

  ;; Step 1: reference frame + origin
  (let [{:keys [ref-frame-index origin-px ref-mat]}
        (select-origin cap total-frames)

        ;; Step 1b: auto-detect registration features and verify tracking quality
        _ (let [scan-result (reg/scan-tracking cap total-frames ref-mat)
                frame-size  {:width  (.get cap org.opencv.videoio.Videoio/CAP_PROP_FRAME_WIDTH)
                              :height (.get cap org.opencv.videoio.Videoio/CAP_PROP_FRAME_HEIGHT)}]
            (when (seq (:ref-points scan-result))
              (verify-registration-tracking cap total-frames
                                            (:frames scan-result)
                                            (:ref-points scan-result)
                                            ref-mat frame-size)))

        ;; Step 3: HSV tuning (done before scale so detection-based scale works)
        {:keys [hsv-params cal-mat]} (tune-hsv cap total-frames det/DEFAULT-HSV)

        ;; Step 2: scale calibration — scans all frames for ellipses
        px-per-in  (or (calibrate-scale cap total-frames hsv-params)
                       (calibrate-scale-manual cal-mat))
        _          (when-not px-per-in
                     (println "WARNING: Scale calibration skipped; defaulting to 9.0 px/in"))]

    (let [px-per-in      (or px-per-in 9.0)
          ;; Step 4: shooter exclusion zone (optional)
          exclusion-rect  (select-exclusion-zone ref-mat)
          ;; Step 5: tracking zones (optional, empty = whole frame)
          tracking-rects  (select-tracking-zones ref-mat)
          config          (cond-> {:ref-frame-index    ref-frame-index
                                   :origin-px          origin-px
                                   :px-per-in          px-per-in
                                   :hsv-params         hsv-params
                                   :ball-diameter-in   BALL-DIAMETER-IN
                                   :tracking-rects     tracking-rects}
                            exclusion-rect (assoc :exclusion-rect exclusion-rect))]
      (println (format "\nSetup complete: origin=%s  scale=%.2f px/in  ref-frame=%d"
                       origin-px px-per-in ref-frame-index))
      (save-config config output-dir)
      config)))
