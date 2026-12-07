package android.provider;

import android.content.ContentResolver;

/** PC stub (tools/mechsim): the Android id is whatever the harness sets, so the PC run picks a chassis profile (the competition robot's). */
public class Settings {
    public static class Secure {
        public static final String ANDROID_ID = "android_id";
        public static String id = "pc-sim";

        public static String getString(ContentResolver resolver, String name) {
            return id;
        }
    }
}
