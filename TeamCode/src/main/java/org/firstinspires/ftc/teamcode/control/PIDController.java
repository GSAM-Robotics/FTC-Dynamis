package org.firstinspires.ftc.teamcode.control;

public class PIDController {

    private final double kp;
    private final double ki;
    private final double kd;

    private double integral = 0.0;
    private double previousError = 0.0;

    private long previousTime = 0;
    private boolean firstCalculation = true;

    private static final double MAX_INTEGRAL = 20.0;

    public PIDController(double kp, double ki, double kd) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
    }

    public double calculate(double target, double current) {
        double error = target - current;
        long currentTime = System.nanoTime();

        if (firstCalculation) {
            previousError = error;
            previousTime = currentTime;
            firstCalculation = false;

            return kp * error;
        }

        double dt = (currentTime - previousTime) / 1e9;

        if (dt <= 0.0) return kp * error + ki * integral;

        integral += error * dt;

        integral = Math.max(-MAX_INTEGRAL,
                Math.min(MAX_INTEGRAL, integral));

        double derivative = (error - previousError) / dt;

        previousError = error;
        previousTime = currentTime;

        return kp * error + ki * integral + kd * derivative;
    }

    public void reset() {
        integral = 0.0;
        previousError = 0.0;
        previousTime = 0;
        firstCalculation = true;
    }
}