(defproject trajec "0.1.0"
  :description "Ball trajectory analysis from high-frame-rate video"
  :license {:name "EPL-2.0 OR GPL-2.0-or-later WITH Classpath-exception-2.0"
            :url "https://www.eclipse.org/legal/epl-2.0/"}
  :dependencies [[org.clojure/clojure "1.11.1"]
                 [org.clojure/tools.cli "1.1.230"]
                 [org.clojure/data.csv "1.1.0"]
                 [org.jfree/jfreechart "1.5.4"]
                 ;; OpenCV JAR installed via: scripts/install-opencv.sh
                 [opencv/opencv "4.13.0"]]
  :java-source-paths ["java"]
  :main ^:skip-aot trajec.core
  :target-path "target/%s"
  :jvm-opts ["-Djava.library.path=/Users/timsnyder/.opencv-java:/Users/timsnyder/.opencv-java/build/lib"
             "--enable-native-access=ALL-UNNAMED"]
  :profiles {:uberjar {:aot :all
                       :jvm-opts ["-Dclojure.compiler.direct-linking=true"
                                  "-Djava.library.path=/Users/timsnyder/.opencv-java"]}})
