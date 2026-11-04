package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.util.Timer;

public class TimerEx extends Timer {
    private long threshold;

    public TimerEx( long value ) {
        this.setThreshold( value );
    }

    public long getThreshold() {
        return this.threshold;
    }

    public boolean expired() {
        return this.getElapsedTime() > this.threshold ;
    }

    public void setThreshold( long value ) {
        this.threshold = value;
    }

    public void changeThreshold( long delta ) {
        this.setThreshold( this.threshold + delta);
    }
}
