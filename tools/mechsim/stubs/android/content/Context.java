package android.content;

/** PC stub (tools/mechsim) of the one Context call the robot code makes (ChassisProfile.currentHubIds). */
public abstract class Context {
    public ContentResolver getContentResolver() {
        return new ContentResolver();
    }
}
