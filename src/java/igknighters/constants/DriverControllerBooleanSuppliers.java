package igknighters.constants;

//singleton class to get booleansuppliers from driver controller. This is made for the purpose of controlling LEDS. 
//Please consider whether or not you can use commmands for your problem before using this
public class DriverControllerBooleanSuppliers {
    private DriverControllerBooleanSuppliers(){}
    private static final DriverControllerBooleanSuppliers instance = new DriverControllerBooleanSuppliers();
    public static DriverControllerBooleanSuppliers getInstance(){
        return instance;
    }
    
    private boolean A;
    private boolean B;
    private boolean X;
    private boolean Y;

}
