package igknighters.constants;

import java.util.function.BooleanSupplier;

// singleton class to get booleansuppliers from driver controller. This is made for the purpose of
// controlling LEDS.
// Please consider whether or not you can use commmands for your problem before using this
public enum LEDSuppliers {
    INSTANCE;

    private BooleanSupplier A;
    private BooleanSupplier B;
    private BooleanSupplier X;
    private BooleanSupplier Y;
    private BooleanSupplier Back;
    private BooleanSupplier Start;
    private BooleanSupplier LB;
    private BooleanSupplier RB;
    private BooleanSupplier LS;
    private BooleanSupplier RS;
    private BooleanSupplier LT;
    private BooleanSupplier RT;
    private BooleanSupplier DPR;
    private BooleanSupplier DPD;
    private BooleanSupplier DPU;
    private BooleanSupplier DPL;

    public BooleanSupplier A() {
        return A;
    }
    
    public BooleanSupplier B() {
        return B;
    }

    public BooleanSupplier X() {
        return X;
    }

    public BooleanSupplier Y() {
        return Y;
    }
    
    public BooleanSupplier Back() {
        return Back;
    }
    
    public BooleanSupplier Start() {
        return Start;
    }
    
    public BooleanSupplier LB() {
        return LB;
    }
    
    public BooleanSupplier RB() {
        return RB;
    }
    
    public BooleanSupplier LS() {
        return LS;
    }

    public BooleanSupplier RS() {
        return RS;
    }

    public BooleanSupplier LT() {
        return LT;
    }

    public BooleanSupplier RT() {
        return RT;
    }
    
    public BooleanSupplier DPR() {
        return DPR;
    }

    public BooleanSupplier DPD() {
        return DPU;
    }

    public BooleanSupplier DPU() {
        return DPD;
    }

    public BooleanSupplier DPL() {
        return DPL;
    }


    public void setA(BooleanSupplier newBool) {
        A = newBool;
    }

    public void setB(BooleanSupplier newBool) {
        B = newBool;
    }

    public void setX(BooleanSupplier newBool) {
        X = newBool;
    }

    public void setY(BooleanSupplier newBool) {
        Y = newBool;
    }

    public void setBack(BooleanSupplier newBool) {
        Back = newBool;
    }

    public void setStart(BooleanSupplier newBool) {
        Start = newBool;
    }

    public void setLB(BooleanSupplier newBool) {
        LB = newBool;
    }

    public void setRB(BooleanSupplier newBool) {
        RB = newBool;
    }

    public void setLS(BooleanSupplier newBool) {
        LS = newBool;
    }

    public void setRS(BooleanSupplier newBool) {
        RS = newBool;
    }

    public void setLT(BooleanSupplier newBool) {
        LT = newBool;
    }

    public void setRT(BooleanSupplier newBool) {
        RT = newBool;
    }

    public void setDPR(BooleanSupplier newBool) {
        DPR = newBool;
    }

    public void setDPD(BooleanSupplier newBool) {
        DPD = newBool;
    }

    public void setDPU(BooleanSupplier newBool) {
        DPU = newBool;
    }

    public void setDPL(BooleanSupplier newBool) {
        DPL = newBool;
    }
}
