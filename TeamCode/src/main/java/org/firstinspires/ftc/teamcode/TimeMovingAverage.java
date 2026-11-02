package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayDeque;
import java.util.Iterator;

public class TimeMovingAverage {
    private static class Sample {
        final double time;
        final double value;

        Sample(double time, double value) {
            this.time = time;
            this.value = value;
        }
    }

    private final ElapsedTime timer = new ElapsedTime();
    private final ArrayDeque<Sample> samples = new ArrayDeque<>();

    private double windowSeconds;

    public TimeMovingAverage(double windowSeconds) {
        setWindow(windowSeconds);
    }

    public void setWindow(double seconds) {
        if (seconds <= 0 || !Double.isFinite(seconds)) {
            throw new IllegalArgumentException("Window must be positive and finite");
        }

        this.windowSeconds = seconds;
        removeOldSamples();
    }

    public double getWindow() {
        return windowSeconds;
    }

    public double add(double value) {
        double now = timer.seconds();

        samples.addLast(new Sample(now, value));
        removeOldSamples();

        double sum = 0;
        for (Sample sample : samples) {
            sum += sample.value;
        }

        return sum / samples.size();
    }

    public double getAverage() {
        removeOldSamples();

        if (samples.isEmpty()) {
            return 0;
        }

        double sum = 0;
        for (Sample sample : samples) {
            sum += sample.value;
        }

        return sum / samples.size();
    }

    public void reset() {
        samples.clear();
        timer.reset();
    }

    private void removeOldSamples() {
        double cutoff = timer.seconds() - windowSeconds;

        while (!samples.isEmpty() && samples.peekFirst().time < cutoff) {
            samples.removeFirst();
        }
    }
}
