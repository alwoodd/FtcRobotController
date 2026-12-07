package org.firstinspires.ftc.teamcode.experimental;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import java.util.ArrayList;
import java.util.List;

@TeleOp
public class CalculateMeanNormalizedColor extends OpMode {
    NormalizedColorSensor intakeColorSensor;
    List<Float> reds;
    List<Float> greens;
    List<Float> blues;

    Float averageRed = 0F;
    Float averageGreen = 0F;
    Float averageBlue = 0F;

    final Float COLOR_THRESHOLD = .0009F;
    int sampleCount = 0;

    @Override
    public void init() {
        intakeColorSensor = hardwareMap.get(NormalizedColorSensor.class, "intakeColorSensor");

        reds = new ArrayList<>(100);
        greens = new ArrayList<>(100);
        blues = new ArrayList<>(100);
    }

    @Override
    public void loop() {
        NormalizedRGBA RGB = intakeColorSensor.getNormalizedColors();

        telemetry.addData("current red  ", RGB.red);
        telemetry.addData("current green", RGB.green);
        telemetry.addData("current blue ", RGB.blue);

        if (RGB.red > COLOR_THRESHOLD && RGB.green > COLOR_THRESHOLD && RGB.blue > COLOR_THRESHOLD) {
            NormalizedRGBA nRGB = normalize(RGB);
            reds.add(nRGB.red);
            greens.add(nRGB.green);
            blues.add(nRGB.blue);
            sampleCount++;

            averageRed = average(reds);
            averageGreen = average(greens);
            averageBlue = average(blues);

        }

        telemetry.addLine();
        telemetry.addData("sample count", sampleCount);
        telemetry.addLine();
        telemetry.addData("average red  ", averageRed);
        telemetry.addData("average green", averageGreen);
        telemetry.addData("average blue ", averageBlue);
    }

    static Float average(List<Float> colorSamples) {
        Float total = 0f;
        for (Float sample : colorSamples) {
            total += sample;
        }

        return total / colorSamples.size();
    }

    static NormalizedRGBA normalize(NormalizedRGBA rgba) {
        NormalizedRGBA result = new NormalizedRGBA();

        float sum = rgba.red + rgba.green + rgba.blue;

        if (sum > 0) {
            result.red   = rgba.red   / sum;
            result.green = rgba.green / sum;
            result.blue  = rgba.blue  / sum;
        }

        result.alpha = rgba.alpha;

        return result;
    }
}
