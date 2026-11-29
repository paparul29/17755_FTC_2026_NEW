package org.firstinspires.ftc.teamcode.CerboUtil.Interpolation;

public interface Interpolable<T> {

    T interpolate(T other, double x);

}