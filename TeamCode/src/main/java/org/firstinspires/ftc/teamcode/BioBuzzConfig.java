package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;

/**
 * BioBuzzConfig: Simple JSON-like configuration manager stored on the Control Hub.
 * This allows you to tune robot parameters (like target_ty, Kp_turn, etc.) 
 * without needing to recompile the Java code.
 */
public class BioBuzzConfig {

    public double targetTy = 6.0;      // Target vertical angle (Ty) for approaching
    public double kpTurn = 0.02;       // Turning proportional gain
    public double kpDrive = 0.012;     // Drive proportional gain
    public double maxAutoSpeed = 0.35; // Max speed during auto-approach/aim

    private static final String CONFIG_FILENAME = "biobuzz_settings.json";

    public static BioBuzzConfig load() {
        BioBuzzConfig config = new BioBuzzConfig();
        try {
            File file = new File(AppUtil.ROOT_FOLDER, CONFIG_FILENAME);
            if (file.exists()) {
                FileInputStream fis = new FileInputStream(file);
                InputStreamReader isr = new InputStreamReader(fis, StandardCharsets.UTF_8);
                StringBuilder sb = new StringBuilder();
                char[] buffer = new char[1024];
                int n;
                while ((n = isr.read(buffer)) != -1) {
                    sb.append(buffer, 0, n);
                }
                isr.close();
                fis.close();

                String json = sb.toString();
                config.targetTy = extractJsonDouble(json, "target_ty", config.targetTy);
                config.kpTurn = extractJsonDouble(json, "kp_turn", config.kpTurn);
                config.kpDrive = extractJsonDouble(json, "kp_drive", config.kpDrive);
                config.maxAutoSpeed = extractJsonDouble(json, "max_auto_speed", config.maxAutoSpeed);
            } else {
                // Save default file if it doesn't exist yet
                config.save();
            }
        } catch (Exception e) {
            // Fallback to defaults on error
        }
        return config;
    }

    public void save() {
        try {
            File file = new File(AppUtil.ROOT_FOLDER, CONFIG_FILENAME);
            FileOutputStream fos = new FileOutputStream(file);
            OutputStreamWriter osw = new OutputStreamWriter(fos, StandardCharsets.UTF_8);
            String json = "{\n" +
                    "  \"target_ty\": " + targetTy + ",\n" +
                    "  \"kp_turn\": " + kpTurn + ",\n" +
                    "  \"kp_drive\": " + kpDrive + ",\n" +
                    "  \"max_auto_speed\": " + maxAutoSpeed + "\n" +
                    "}";
            osw.write(json);
            osw.flush();
            osw.close();
            fos.close();
        } catch (Exception ignored) {}
    }

    private static double extractJsonDouble(String json, String key, double defaultValue) {
        try {
            int idx = json.indexOf("\"" + key + "\"");
            if (idx == -1) return defaultValue;
            int colon = json.indexOf(':', idx);
            if (colon == -1) return defaultValue;
            int comma = json.indexOf(',', colon);
            if (comma == -1) comma = json.indexOf('}', colon);
            if (comma == -1) return defaultValue;
            String valStr = json.substring(colon + 1, comma).trim();
            return Double.parseDouble(valStr);
        } catch (Exception e) {
            return defaultValue;
        }
    }
}
