(ns trajec.video
  "Video I/O via OpenCV VideoCapture.
   Timestamps use actual-fps (120) not stored fps (30)."
  (:import [org.opencv.videoio VideoCapture Videoio]
           [org.opencv.core Mat]))

(defn open-video
  "Open a video file. Returns a VideoCapture or throws."
  [path]
  (let [cap (VideoCapture. path)]
    (when-not (.isOpened cap)
      (throw (ex-info (str "Cannot open video: " path) {:path path})))
    cap))

(defn video-info
  "Return metadata map for an open VideoCapture."
  [^VideoCapture cap]
  {:stored-fps    (.get cap Videoio/CAP_PROP_FPS)
   :frame-count   (long (.get cap Videoio/CAP_PROP_FRAME_COUNT))
   :width         (long (.get cap Videoio/CAP_PROP_FRAME_WIDTH))
   :height        (long (.get cap Videoio/CAP_PROP_FRAME_HEIGHT))})

(defn frame-seq
  "Lazy sequence of frames from cap between start and end (inclusive).
   Each element: {:index n :real-time-s t :mat Mat}
   actual-fps is used to compute real timestamps (not stored fps)."
  [^VideoCapture cap actual-fps start end]
  (when (pos? start)
    (.set cap Videoio/CAP_PROP_POS_FRAMES (double start)))
  (letfn [(step [idx]
            (lazy-seq
             (when (<= idx end)
               (let [frame (Mat.)]
                 (if (.read cap frame)
                   (cons {:index       idx
                          :real-time-s (/ idx (double actual-fps))
                          :mat         frame}
                         (step (inc idx)))
                   nil)))))]
    (step start)))

(defn read-frame
  "Read a single frame at frame-index (seeks). Returns Mat or nil."
  [^VideoCapture cap frame-index]
  (let [frame (Mat.)]
    (.set cap Videoio/CAP_PROP_POS_FRAMES (double frame-index))
    (when (.read cap frame) frame)))

(defn close-video [^VideoCapture cap]
  (.release cap))
