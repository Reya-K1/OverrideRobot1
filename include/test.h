void test_HighAIVisionSensor();

void test_LowOpticalSensor();

class OpticalSensor {
    private:
        optical sensor;

    public:
        /** 
            * Constructor
        */
        OpticalSensor(optical sensor);
        ~OpticalSensor();

        void print_values();

};