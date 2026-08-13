/**
* Name: NagelSchreckenberg
* Description: GAMA implementation of the Nagel-Schreckenberg model for traffic jams simulation. This model can disply multiple parallel lanes at once.
* Author: Baptiste Lesquoy
* Tags: Mobility, Driving, Cellular Automata
*/
model NagelSchreckenberg

global torus:true {
	
	int max_velocity <- 5;
	int highway_width <- 100;
	int highway_lanes <- 1;
	float slow_down_proba <- 0.3 min:0.0 max:1.0;
	float car_density <- 0.35 min:0.0 max:1.0;
	
	init {
		loop lane over:range(highway_lanes-1){
			loop idx over:sample(range(highway_width-1),int(car_density*highway_width), false
			) {
				highway[idx, lane].isOccupied <- true;
				highway[idx, lane].tmp_occupied <- true;
				highway[idx, lane].color <- #black;
			}			
		}
	}
	
	reflex update_cars{
		ask highway{
			velocity <- tmp_velocity;
			isOccupied <- tmp_occupied;
			color <- getColor();
		}
	}
}

grid highway height:highway_lanes width:highway_width parallel:true{
	
	// General grid parameters
	bool isOccupied; // True if a car occupies this cell at a given cycle
	rgb color <- getColor();
	
	// Car parameters and dynamics
	int velocity <- 0;
	
	int tmp_velocity;
	bool tmp_occupied;
	
	reflex dynamics when:isOccupied {
		
		tmp_velocity <- velocity;// we need to work with buffer values because of the execution order
		tmp_occupied <- true;
		
		// First accelerate if possible
		if tmp_velocity < max_velocity {
			tmp_velocity <- tmp_velocity + 1;
		}
		
		// Then clamping the speed: velocity = #cells reached at next step, we clamp to avoid 
		// colliding with a car in front of us
		loop i from:1 to:tmp_velocity{
			if highway[(grid_x + i) mod highway_width, grid_y].isOccupied {
				tmp_velocity <- i - 1;
				break;
			}
		}
		
		// Random slow down
		if tmp_velocity > 1 and flip(slow_down_proba) {
			tmp_velocity <- tmp_velocity - 1;
		}
		
		// Moving the car
		tmp_occupied <- false;
		ask highway[(grid_x + tmp_velocity) mod highway_width, grid_y]{
			tmp_velocity <- myself.tmp_velocity;
			tmp_occupied <- true;
		}
	}
	
	rgb getColor(){
		return isOccupied ? #black : #white;
	}
}

experiment "Original Nagel-Schreckenberg model" {
	
	parameter "Number of lanes" var:highway_lanes;
	parameter "Number of cells per lane" var:highway_width;
	parameter "Probability of slowing down" var: slow_down_proba;
	parameter "Car density" var:car_density;
	parameter "Maximum velocity" var: max_velocity;
	float minimum_cycle_duration <- 0.5#s;
	
	output synchronized:true {
		display main  type:2d antialias:false {
			grid highway;
		}
	}
}
