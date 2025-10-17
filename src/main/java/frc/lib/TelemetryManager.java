package frc.lib;

import java.util.HashMap;
import java.util.Map;

import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class TelemetryManager {

    private static final NetworkTableInstance instance = NetworkTableInstance.getDefault();
    private static final Map<String, NetworkTable> tableCache = new HashMap<>();
    private static final Map<String, NetworkTableEntry> entryCache = new HashMap<>();

    private static final Map<String, Mechanism2d> mech2dMap = new HashMap<>();
    private static final Map<String, MechanismRoot2d> mech2dRootMap = new HashMap<>();
    private static final Map<String, Map<String, MechanismLigament2d>> mech2dLigaments = new HashMap<>();

    // === NetworkTables Telemetry ===
    public static NetworkTable getTable(String name) {
        return tableCache.computeIfAbsent(name, k -> instance.getTable("Telemetry").getSubTable(name));
    }

    public static void publish(String mechName, String key, double value) {
        entryCache
            .computeIfAbsent(mechName + "/" + key, k -> getTable(mechName).getEntry(key))
            .setDouble(value);
    }

    public static void publish(String mechName, String key, boolean value) {
        entryCache
            .computeIfAbsent(mechName + "/" + key, k -> getTable(mechName).getEntry(key))
            .setBoolean(value);
    }

    public static void publish(String mechName, String key, String value) {
        entryCache
            .computeIfAbsent(mechName + "/" + key, k -> getTable(mechName).getEntry(key))
            .setString(value);
    }

    public static void flush() {
        instance.flush();
    }

    // === Mechanism2D Management ===
    public static Mechanism2d registerMechanism2d(String name, double width, double height) {
        Mechanism2d mech = new Mechanism2d(width, height);
        mech2dMap.put(name, mech);
        mech2dRootMap.put(name, mech.getRoot(name + "_Root", width / 2, 10));
        mech2dLigaments.put(name, new HashMap<>());
        SmartDashboard.putData(name + "_2D", mech);
        return mech;
    }

    public static void addLigament2d(String mechName, String ligamentName, double length, double angleDeg) {
        var root = mech2dRootMap.get(mechName);
        if (root == null) return;
        var ligament = new MechanismLigament2d(ligamentName, length, angleDeg);
        mech2dLigaments.get(mechName).put(ligamentName, ligament);
        root.append(ligament);
    }

    public static void updateLigament2d(String mechName, String ligamentName, double length, double angleDeg) {
        var ligament = mech2dLigaments.get(mechName).get(ligamentName);
        if (ligament != null) {
            ligament.setLength(length);
            ligament.setAngle(angleDeg);
        }
    }
}
