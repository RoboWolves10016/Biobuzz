package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.HiveState;
import org.firstinspires.ftc.teamcode.RobotState;

import java.util.ArrayList;
import java.util.List;

public class Limelight extends Subsystem {
    RobotState robotState;
    private final Telemetry telemetry;
    private Limelight3A limelight;

    private LLResult latestResult;
    private List<Integer> lastVisibleTags;
    private HiveState redState;
    private HiveState blueState;

    public Limelight(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        robotState = RobotState.getInstance();

        lastVisibleTags = new ArrayList<>();

        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.start();
    }

    @Override
    public void run() {
        latestResult = limelight.getLatestResult();

        List<LLResultTypes.FiducialResult> tags = latestResult.getFiducialResults();
        List<Integer> tagIds = new ArrayList<>();
        for (int i = 0; i < tags.size(); ++i) {
            tagIds.add(tags.get(i).getFiducialId());
        }
        if (!tagIds.isEmpty()) lastVisibleTags = tagIds;

        updateTelemetry();
    }

    @Override
    protected void updateTelemetry() {
        telemetry.addData("SeesTipRed", didHiveTip(Alliance.RED));
        telemetry.addData("SeesTipBlue", didHiveTip(Alliance.BLUE));
    }

    @Override
    public void stop() {

    }
    public boolean seesRedLeft() {
        for (int i = 0; i < lastVisibleTags.size(); ++i) {
            int id = lastVisibleTags.get(i);
            if (id >= 30 && id < 34) return true;
        }
        return false;
    }

    public boolean seesRedRight() {
        for (int i = 0; i < lastVisibleTags.size(); ++i) {
            int id = lastVisibleTags.get(i);
            if (id >= 34 && id < 38) return true;
        }
        return false;
    }

    public boolean seesBlueLeft() {
        for (int i = 0; i < lastVisibleTags.size(); ++i) {
            int id = lastVisibleTags.get(i);
            if (id >= 38 && id < 42) return true;
        }
        return false;
    }

    public boolean seesBlueRight() {
        for (int i = 0; i < lastVisibleTags.size(); ++i) {
            int id = lastVisibleTags.get(i);
            if (id >= 42 && id < 46) return true;
        }
        return false;
    }

    public boolean seesLeft(Alliance alliance) {
        if (alliance == Alliance.RED) return seesRedLeft();
        return seesBlueLeft();
    }

    public boolean seesRight(Alliance alliance) {
        if (alliance == Alliance.RED) return seesRedRight();
        return seesBlueRight();
    }


    public boolean didHiveTip(Alliance alliance) {
        if (alliance == Alliance.RED) {
            if (!seesRedRight()) return false;
            List<LLResultTypes.FiducialResult> fiducials = latestResult.getFiducialResults();
            for (int i = 0; i < fiducials.size(); ++i) {
                LLResultTypes.FiducialResult f = fiducials.get(i);
                if (f.getFiducialId() >= 34 && f.getFiducialId() < 38) return f.getTargetYDegrees() > 0;
            }
            return false;
        }

        if (!seesBlueRight()) return false;
        List<LLResultTypes.FiducialResult> fiducials = latestResult.getFiducialResults();
        for (int i = 0; i < fiducials.size(); ++i) {
            LLResultTypes.FiducialResult f = fiducials.get(i);
            if (f.getFiducialId() >= 42 && f.getFiducialId() < 46) return f.getTargetYDegrees() > 0;
        }
        return false;
    }

}
