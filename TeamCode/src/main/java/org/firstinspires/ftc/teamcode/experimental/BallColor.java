package org.firstinspires.ftc.teamcode.experimental;

import androidx.annotation.NonNull;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

/**
 * Contains the calculations to determine pollen and nectar colors.
 */
public enum BallColor {
    RED,
    BLUE,
    YELLOW,
    UNKNOWN,
    INSTANCE;

    //These mean, normalized RGB values came from taking many samples,
    private static final float[] blueRGBs = {
        .0856F, //red
        .2169F, //green
        .6976F  //blue
    };
    private static final float[] redRGBs = {
        .4401F, //red
        .3205F, //green
        .2393F  //blue
    };
    private static final float[] yellowRGBs = {
        .2771F, //red
        .5094F, //green
        .2135F  //blue
    };

    /**
     * The NormalizedColorSensor's RGB values must be above this threshold
     * before BallColor is not UNKNOWN.
     */
    private final float COLOR_THRESHOLD = .0010F;

    /**
     * Get the BallColor enum for the passed colorSensor.
     * @param colorSensor NormalizedColorSensor from which detected color is determined.
     * @return BallColor
     */
    public BallColor getBallColor(@NonNull NormalizedColorSensor colorSensor) {
        BallColor ballColor = BallColor.UNKNOWN;
        NormalizedRGBA nRGB = colorSensor.getNormalizedColors();

        if (nRGB.red > COLOR_THRESHOLD && nRGB.green > COLOR_THRESHOLD && nRGB.blue > COLOR_THRESHOLD) {
            nRGB = normalize(nRGB);
            float redColorScore = calculateColorScore(redRGBs, nRGB);
            float blueColorScore = calculateColorScore(blueRGBs, nRGB);
            float yellowColorScore = calculateColorScore(yellowRGBs, nRGB);
            float lowScore;

            if (redColorScore < blueColorScore) {
                ballColor = BallColor.RED;
                lowScore = redColorScore;
            }
            else {
                ballColor = BallColor.BLUE;
                lowScore = blueColorScore;
            }

            if (yellowColorScore < lowScore) {
                ballColor = BallColor.YELLOW;
            }
        }

        return ballColor;
    }

    /**
     * Calculate a Manhattan Distance score for the passed NormalizedRGBA
     * against the passed RGB color array. The lower the score, the better the color match.
     * @param targetRGBs One of red, blue, or yellow RGB arrays.
     * @param currentnRGB The NormalizeRGBA returned from normalize(colorSensor.getNormalizedColors().
     * @return float Score
     */
    static float calculateColorScore(@NonNull float[] targetRGBs, @NonNull NormalizedRGBA currentnRGB) {
        float manhattanDistance = 0F;

        manhattanDistance += Math.abs(targetRGBs[0] - currentnRGB.red);
        manhattanDistance += Math.abs(targetRGBs[1] - currentnRGB.green);
        manhattanDistance += Math.abs(targetRGBs[2] - currentnRGB.blue);

        return manhattanDistance;
    }

    /**
     * Normalization algorithm for the passed NormalizedRGBA.
     * @param rgba NormalizedRGBA
     * @return new NormalizedRGBA
     */
    @NonNull
    static NormalizedRGBA normalize(@NonNull NormalizedRGBA rgba) {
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
