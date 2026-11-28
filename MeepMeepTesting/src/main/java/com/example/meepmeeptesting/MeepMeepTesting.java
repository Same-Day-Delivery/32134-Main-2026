package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.image.BufferedImage;
import java.io.IOException;
import java.io.InputStream;

import javax.imageio.ImageIO;

public class MeepMeepTesting {

    private static BufferedImage loadScaled(String resource, int size) throws IOException {
        try (InputStream in = MeepMeepTesting.class.getResourceAsStream(resource)) {
            if (in == null) throw new IOException("Resource not found: " + resource);
            BufferedImage raw = ImageIO.read(in);

            BufferedImage scaled = new BufferedImage(size, size, BufferedImage.TYPE_INT_ARGB);
            Graphics2D g = scaled.createGraphics();
            g.setRenderingHint(RenderingHints.KEY_INTERPOLATION,
                    RenderingHints.VALUE_INTERPOLATION_BICUBIC);
            g.setRenderingHint(RenderingHints.KEY_RENDERING, RenderingHints.VALUE_RENDER_QUALITY);
            g.drawImage(raw, 0, 0, size, size, null);
            g.dispose();
            return scaled;
        }
    }

    public static void main(String[] args) throws Exception {
        BufferedImage img = loadScaled("/field.png", 800);

        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .build();

        // Same start pose as the real trajectorySequenceBuilder
        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(-70, 15, Math.toRadians(0)))
                // Markers (launcher / intake / pass) have no visual effect in MeepMeep,
                // so only the timing they sit between is kept:

                // shoot + intake spin-up
                .waitSeconds(3)
                // startPass
                .waitSeconds(5)
                // stopPass

                .strafeTo(new Vector2d(-50, 55))
                .turn(Math.toRadians(90))
                .strafeTo(new Vector2d(28, 69))
                .build());

        meepMeep.setBackground(img)
                .addEntity(myBot)
                .start();
    }
}