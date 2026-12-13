package org.firstinspires.ftc.teamcode.robot.hardware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxNackException;
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import java.util.List;

/**
 * What each hub draws from the battery, what its six servo ports draw together, and the hub's
 * reading of its own 5 V supply, for test OpModes. Re-read only every 250 ms, because each read
 * is a slow hub call: keep it out of the match loop.
 *
 * It shows a servo that is pushing against something without touching the servo. A servo that is
 * blocked, or two servos pushing against each other, draw their stall current for as long as they
 * are told to hold (an Axon MINI about 3 A at 5 V, which is more than 1 A at the battery), so the
 * current goes up and stays up while nothing moves. A servo that only holds its place draws
 * almost nothing. The servo ports' number is the servos alone; the battery number has the hub and
 * everything else plugged into it in it too, so compare its readings with each other.
 */
public class HubPower {
    private static final double REFRESH_MS = 250;
    // A 5 V reading under this is low: what is plugged into the hub wants more than its 5 V supply
    // gives. The servo ports also have their own limit (2 A for each pair of ports), which this
    // reading may not show.
    private static final double LOW_5V_VOLTS = 4.75;

    private final List<LynxModule> hubs;
    // The most each hub's servo ports have drawn since this was made, in amps.
    private final double[] highestServoAmps;
    private final ElapsedTime sinceRead = new ElapsedTime();
    private boolean hasRead = false;
    private double amps = 0;
    private double servoAmps = 0;
    private String status = "";

    public HubPower(HardwareMap hardwareMap) {
        hubs = hardwareMap.getAll(LynxModule.class);
        highestServoAmps = new double[hubs.size()];
    }

    /** The battery current of all hubs together, in amps. */
    public double amps() {
        refresh();
        return amps;
    }

    /** What the servo ports of all hubs draw together, in amps. */
    public double servoAmps() {
        refresh();
        return servoAmps;
    }

    /** One telemetry line: each hub's battery current, servo ports current and 5 V reading. */
    public String status() {
        refresh();
        return status;
    }

    private void refresh() {
        if (hasRead && sinceRead.milliseconds() < REFRESH_MS) return;
        hasRead = true;
        sinceRead.reset();
        double total = 0;
        double servoTotal = 0;
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < hubs.size(); i++) {
            LynxModule hub = hubs.get(i);
            double hubAmps = hub.getCurrent(CurrentUnit.AMPS);
            double servos = servoPortAmps(hub);
            double fiveVolts = hub.getAuxiliaryVoltage(VoltageUnit.VOLTS);
            total += hubAmps;
            String servoText = "?";
            if (!Double.isNaN(servos)) {
                servoTotal += servos;
                highestServoAmps[i] = Math.max(highestServoAmps[i], servos);
                servoText = String.format("%.2f A (highest %.2f)", servos, highestServoAmps[i]);
            }
            if (text.length() > 0) text.append("; ");
            // The hub the robot controller talks to directly is the parent: on our robot, the Control Hub.
            text.append(String.format("%s %.2f A, servo ports %s, 5 V at %.2f V%s", hub.isParent() ? "Control Hub" : "Expansion Hub",
                    hubAmps, servoText, fiveVolts, fiveVolts < LOW_5V_VOLTS ? " (LOW)" : ""));
        }
        amps = total;
        servoAmps = servoTotal;
        status = text.length() > 0 ? text.toString() : "no hub found";
    }

    /** What a hub's six servo ports draw together, in amps, as the hub measures it. NaN if the hub gives no answer. */
    private static double servoPortAmps(LynxModule hub) {
        try {
            // The question LynxModule.getCurrent() asks for the battery, asked for the servo ports.
            LynxGetADCCommand command = new LynxGetADCCommand(hub, LynxGetADCCommand.Channel.SERVO_CURRENT,
                    LynxGetADCCommand.Mode.ENGINEERING);
            return command.sendReceive().getValue() / 1000.0; // the hub answers in milliamps
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return Double.NaN;
        } catch (LynxNackException | RuntimeException e) {
            return Double.NaN;
        }
    }
}
