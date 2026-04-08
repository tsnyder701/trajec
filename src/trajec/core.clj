(ns trajec.core
  "Main entry point and pipeline orchestration."
  (:require [clojure.tools.cli :as cli]
            [clojure.java.io   :as io]
            [trajec.video        :as vid]
            [trajec.detection    :as det]
            [trajec.tracking     :as trk]
            [trajec.registration :as reg]
            [trajec.setup        :as setup]
            [trajec.output       :as out])
  (:import [org.opencv.core Mat])
  (:gen-class))

;; ---- Load OpenCV native library ------------------------------------------

(def ^:private OPENCV-DYLIB
  (str (System/getProperty "user.home") "/.opencv-java/libopencv_java4130.dylib"))

(defn load-opencv []
  (let [lib (java.io.File. OPENCV-DYLIB)]
    (when-not (.exists lib)
      (println "ERROR: OpenCV Java native library not found at" OPENCV-DYLIB)
      (println "Run: scripts/install-opencv.sh")
      (System/exit 1))
    (try
      ;; Must load via a system-classloader class so JNI binds to OpenCV's classloader
      (trajec.NativeLoader/load (.getAbsolutePath lib))
      (catch UnsatisfiedLinkError e
        (println "ERROR: Failed to load OpenCV native library:" (.getMessage e))
        (println "Dependency missing? Check: otool -L" (.getAbsolutePath lib))
        (System/exit 1)))))

;; ---- CLI ------------------------------------------------------------------

(def cli-options
  [["-i" "--input FILE"    "Input MP4 video file" :default nil]
   ["-o" "--output DIR"    "Output directory"     :default "results"]
   ["-f" "--actual-fps N"  "Actual capture FPS (default 120)"
    :default 120 :parse-fn #(Integer/parseInt %)]
   ["-r" "--frame-range S:E" "Process frames S to E only (e.g. 100:500)"
    :default nil]
   ["-p" "--poly-degree N" "Polynomial fit degree (default 4)"
    :default 4 :parse-fn #(Integer/parseInt %)]
   ["-s" "--skip-setup"    "Load saved setup from output dir, skip interactive setup"
    :default false]
   ["-v" "--verbose"       "Print per-frame detection info"
    :default false]
   ["-h" "--help"]])

(defn parse-frame-range [s total]
  (if s
    (let [[a b] (clojure.string/split s #":")]
      [(Integer/parseInt a) (Integer/parseInt b)])
    [0 (dec total)]))

;; ---- Progress display ----------------------------------------------------

(defn- progress-bar [current total width]
  (let [pct    (/ (double current) (max 1.0 (double total)))
        filled (int (* width pct))
        bar    (str (apply str (repeat filled \#))
                    (apply str (repeat (- width filled) \space)))]
    (format "\r[%s] %d/%d (%.1f%%)" bar current total (* 100 pct))))

;; ---- Pipeline ------------------------------------------------------------

(defn run-pipeline
  [{:keys [input output actual-fps frame-range skip-setup poly-degree verbose]}]
  (.mkdirs (io/file output))

  (println "trajec — ball trajectory analysis")
  (println "Input:" input)
  (println "Output:" output)

  (let [cap   (vid/open-video input)
        info  (vid/video-info cap)
        total (:frame-count info)
        [f-start f-end] (parse-frame-range frame-range total)]

    (println (format "Video: %dx%d  stored-fps=%.0f  frames=%d  range=%d-%d"
                     (:width info) (:height info)
                     (:stored-fps info) total f-start f-end))
    (println (format "Actual fps: %d  duration: %.2fs" actual-fps
                     (/ (- f-end f-start) (double actual-fps))))

    ;; Setup
    (let [config (or (and skip-setup (setup/load-config output))
                     (setup/run-setup cap total output))
          _      (when-not config
                   (println "ERROR: No setup config found. Remove --skip-setup.")
                   (System/exit 1))

          {:keys [origin-px px-per-in hsv-params ref-frame-index
                  exclusion-rect tracking-rects]} config
          tracking-rects (or tracking-rects [])
          frame-size {:width (:width info) :height (:height info)}

          ;; Build registrar from reference frame
          ref-frame  (do (.set cap org.opencv.videoio.Videoio/CAP_PROP_POS_FRAMES
                               (double (or ref-frame-index 0)))
                         (let [m (Mat.)] (when (.read cap m) m)))
          registrar  (if ref-frame
                       (reg/make-registrar ref-frame frame-size)
                       (fn [frame] frame))

          ;; Rewind cap after setup (calibration scan leaves it at end)
          _          (.set cap org.opencv.videoio.Videoio/CAP_PROP_POS_FRAMES (double f-start))

          ;; Max gate: ball can move at most ~45 ft/s → ~540 in/s
          ;; At 120fps: 4.5 in/frame × px-per-in, with 2× safety
          max-gate-px (* px-per-in 4.5 2.0)
          tracker     (atom (trk/make-tracker px-per-in origin-px max-gate-px actual-fps))

          expected-ball-px (* px-per-in 6.0)   ; 6 inch diameter
          frames-processed (atom 0)
          frames-with-ball (atom 0)
          writer           (out/open-writer output frame-size (:stored-fps info))]

      (println "\nProcessing frames...")
      (println (format "Writing annotated video to %s/annotated.mp4" output))

      (doseq [{:keys [index real-time-s mat]} (vid/frame-seq cap actual-fps f-start f-end)]
        (let [registered (registrar mat)
              detections (det/detect-balls registered hsv-params
                                           expected-ball-px
                                           {:index index :real-time-s real-time-s :verbose verbose}
                                           {:exclusion-rect exclusion-rect
                                            :tracking-rects tracking-rects})
              _          (swap! tracker trk/step detections index real-time-s)
              active     (trk/active-tracks @tracker)
              annotated  (out/annotate-frame registered active index real-time-s
                                             exclusion-rect tracking-rects)]

          (when verbose
            (println (format "  Frame %d  t=%.3fs  dets=%d  active-tracks=%d"
                             index real-time-s (count detections) (count active)))
            (doseq [d detections]
              (println (format "    det: center=%.0f,%.0f  minor=%.1f  major=%.1f"
                               (first (:center d)) (second (:center d))
                               (double (:minor-axis d)) (double (:major-axis d))))))

          ;; Write every frame to video; annotation appears when balls are active
          (out/write-frame writer annotated)
          (when (seq active)
            (swap! frames-with-ball inc))

          (swap! frames-processed inc)
          (when (zero? (mod @frames-processed 30))
            (print (progress-bar @frames-processed (- f-end f-start) 50))
            (flush))))

      (out/close-writer writer)
      (println)  ; newline after progress bar

      ;; Finalize and output
      (let [{:keys [blur-sum-xy blur-sum-xx blur-n]} @tracker
            fitted (trk/fitted-blur-scale blur-sum-xy blur-sum-xx blur-n)]
        (if fitted
          (println (format "\nBlur-scale calibrated from %d samples: %.2f px/px-per-frame" blur-n fitted))
          (println (format "\nBlur-scale: using fallback %.1f (only %d samples collected)" trk/BLUR-SCALE-FALLBACK blur-n))))
      (let [tracks (trk/all-complete-tracks @tracker)]
        (println (format "Tracking complete: %d ball trajectories found" (count tracks)))
        (println (format "Frames with active ball: %d / %d" @frames-with-ball @frames-processed))

        (if (empty? tracks)
          (println "WARNING: No ball trajectories detected. Check HSV thresholds (try without --skip-setup to re-tune).")
          (do
            (println "Writing CSV...")
            (out/write-csv tracks output)

            (println "Generating plots...")
            (doseq [track tracks]
              (println (format "  Ball %d: %d detections  t=%.3f–%.3fs"
                               (:id track)
                               (count (:detections track))
                               (:real-time-s (first (:detections track)))
                               (:real-time-s (last  (:detections track)))))
              (out/plot-ball-trajectory track poly-degree output))

            (out/plot-summary tracks output)
            (println (format "Done. Results in: %s" output))))))

    (vid/close-video cap)))

;; ---- Entry point ---------------------------------------------------------

(defn -main [& args]
  (load-opencv)
  (let [{:keys [options summary errors]} (cli/parse-opts args cli-options)]
    (cond
      (:help options)
      (do (println "trajec — ball trajectory analysis\n")
          (println summary))

      errors
      (do (doseq [e errors] (println "Error:" e))
          (println summary)
          (System/exit 1))

      (nil? (:input options))
      (do (println "Error: --input is required")
          (println summary)
          (System/exit 1))

      (not (.exists (io/file (:input options))))
      (do (println "Error: input file not found:" (:input options))
          (System/exit 1))

      :else
      (run-pipeline options))))
