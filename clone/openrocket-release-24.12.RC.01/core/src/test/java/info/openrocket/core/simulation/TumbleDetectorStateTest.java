package info.openrocket.core.simulation;

import info.openrocket.core.aerodynamics.AerodynamicForces;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.masscalc.RigidBody;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.TestRockets;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class TumbleDetectorStateTest extends BaseTestCase {
    private SimulationStatus status() {
        return new SimulationStatus(TestRockets.makeEstesAlphaIII().getSelectedConfiguration(),
                new SimulationOptions().toSimulationConditions());
    }

    @Test void detachedBranchesAndStepClonesDoNotShareTumbleHistory() {
        var parent = status();
        parent.setSeparatedStage(true);
        parent.setPitchNaturalFrequency(10);
        for (int i=0;i<=100;i++) parent.getTumbleDetector().update(i*.01,true,.5,30,1.225,10);
        double original = parent.getTumbleDetector().getFilteredAOA();
        for (var copy : new SimulationStatus[] {new SimulationStatus(parent),parent.clone()}) {
            assertNotSame(parent.getTumbleDetector(),copy.getTumbleDetector());
            assertEquals(original,copy.getTumbleDetector().getFilteredAOA());
            assertTrue(copy.isSeparatedStage());
            assertEquals(10,copy.getPitchNaturalFrequency());
            for (int i=101;i<=1000;i++) copy.getTumbleDetector().update(i*.01,true,2,30,1.225,10);
            assertTrue(copy.getTumbleDetector().isTumbling());
            assertEquals(original,parent.getTumbleDetector().getFilteredAOA());
        }
    }

    @Test void pitchResponseScalesWithSpeedAndInverseSquareRootOfInertia() {
        var status = status();
        status.setLaunchRodCleared(true);
        var store = new AbstractSimulationStepper.DataStore();
        store.flightConditions = new FlightConditions(status.getConfiguration());
        store.flightConditions.setAOA(.01);
        store.flightConditions.setVelocity(30);
        store.rocketMass = new RigidBody(new Coordinate(.4,0,0,1),.01,.1);
        store.forces = new AerodynamicForces();
        store.forces.setCP(new Coordinate(1,0,0,2));
        double initial = store.computePitchNaturalFrequency(status);
        assertTrue(initial>0 && Double.isFinite(initial));
        store.flightConditions.setVelocity(60);
        assertEquals(2*initial,store.computePitchNaturalFrequency(status),1e-12);
        store.rocketMass = new RigidBody(new Coordinate(.4,0,0,1),.01,.4);
        assertEquals(initial,store.computePitchNaturalFrequency(status),1e-12);
        store.forces.setCP(new Coordinate(.2,0,0,2));
        assertTrue(Double.isNaN(store.computePitchNaturalFrequency(status)));
        status.setLaunchRodCleared(false);
        assertEquals(0,store.computePitchNaturalFrequency(status));
    }
}
