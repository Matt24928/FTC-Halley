package org.firstinspires.ftc.teamcode.SubSystems;

public class Alliance {
    public enum alliance {
        RED,
        BLUE
    }
    static alliance alliance;
    public Alliance(alliance alliance1){
        alliance = alliance1;
    }
}
