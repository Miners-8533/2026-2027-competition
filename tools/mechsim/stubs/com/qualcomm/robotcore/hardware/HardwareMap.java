package com.qualcomm.robotcore.hardware;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * PC stub of the SDK's HardwareMap for tools/mechsim: a name to device table that the fake devices are put into (the real class needs the Android app). Only the calls the mechanisms make.
 * Like the SDK's, {@link #get} throws for a name that is not there and {@link #tryGet} gives null.
 */
public class HardwareMap {
    public android.content.Context appContext = new android.content.Context() { };
    private final Map<String, Object> devices = new LinkedHashMap<>();

    public void put(String name, Object device) {
        devices.put(name, device);
    }

    public <T> T get(Class<? extends T> type, String name) {
        T d = tryGet(type, name);
        if (d == null) throw new IllegalArgumentException("Unable to find a hardware device with name \"" + name + "\" and type " + type.getSimpleName());
        return d;
    }

    @SuppressWarnings("unchecked")
    public <T> T tryGet(Class<? extends T> type, String name) {
        Object d = devices.get(name);
        return d != null && type.isInstance(d) ? (T) d : null;
    }

    @SuppressWarnings("unchecked")
    public <T> List<T> getAll(Class<? extends T> type) {
        List<T> out = new ArrayList<>();
        for (Object d : devices.values()) if (type.isInstance(d)) out.add((T) d);
        return out;
    }
}
