package trajec;

/**
 * Loads a native library from a class that is itself loaded by the system
 * classloader. This ensures the JNI method binding is visible to other classes
 * loaded by the system classloader (e.g., OpenCV's VideoCapture).
 *
 * Calling System.load directly from Clojure code uses the Clojure
 * DynamicClassLoader, which is a child of the system classloader. JNI native
 * method resolution searches the classloader that defined the declaring class,
 * so the load must happen in the same classloader as the OpenCV JAR classes.
 */
public class NativeLoader {
    public static void load(String absolutePath) {
        System.load(absolutePath);
    }
}
