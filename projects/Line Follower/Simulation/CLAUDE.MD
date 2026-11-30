* Work to be done in this folder (Simulations)

**Background**
- There is a linefollower bot competetion comming up
- we got 30 days to build the bot (1hr a day)
- The code part I want you to do it
- Criterea and situation will be explained by me  (ask if any doubts arise)

+ Redo all the Maps. (videos are not required, some way to know the path taken and speed at moments is enough)

## To - Do, ReWork ##

* Create a 2D simulation of a line follower bot
    - The simulation should contain 3 parts which work indipendantly and only the simulated "Real" world data passing between them.

    - **Parts**
        + The map
            - create a 2D Vector map of the path containing multiple critical points
            - map an contain crossroads, dead ends, loops and multi path solutions. (even mazes)
            - have these be stored in a "maps" folder
            - must contain a start mentioned (not visually just that it has to share this info to the Tester)
            - map can be upto 12x12 feet
            - IRL Measurements (for reference if needed)
                * Start is a T junction where the empty side faces the bot. the end is just a black box of 8x8 inches
                * the bot is considered to have completed the journey when all the sensors turn on (ie all sensors are on the black box)
                * bot will start with all sensors on white
                * The line is 3 cm thick
                * bot will be at most 8x8 Inches

        + The Bot
            - should be a different set of code which only receives whether the 7 IR sensors are on or not
            - set Wheel speeds from -1.5 to 1.5 m/s (individual wheels, [Left_Wheel, Right_Wheel])
            - can only share the moter speeds with the tester
            - **Structure**
                * Midpoint between the wheels is 13.5 cm behind the center IR sensor
                * There are 2 other IR sensors which are Parallel to the wheels and placed 1 cm apart and 1mm behind the central IR sensor on each side (the sensors are 2mm thick).
                * plus there is one more sensore 1.8 cm apart and 2mm behind from the ends of the previous sensors on the ends on both sides
                * the gap between the centers of the wheels is 15.5 cm
                - the center of rotation is exactly between the wheels

        + The Tester
            - [0]Takes one of the maps and places the bot on the start (accourding to the map)
            - [1] gives the bot info of the IR sensors as LSen_Edge, LSen_2, LSen_1, CentSen, RSen_1, RSen_2, RSen_Edge
            - [2]Receives the speed of the wheels as Left_Wheels and Right_Wheel
            - [3] move the bot according to the wheels speed 
                * little side ways slipping on the turns and a little on instant speed ups (very tiny amounts, keep it realistic)
            - Repeat 1,2,3 until simulation time is 2.5 minutes or the bot does not move for 3 seconds
            - then place it at the start again after the bot has come up with the fastes path (by itself)
            - Run simulation at 3000 fps
        
    - **Tweaks/Learn**
        * Run the Tester multiple times testing and correcting errors by the bot until the bot works well to maximize scoring
            + Scoring = A (25 x checkpoints covered) + B (30 if Dry Run completed) + C (180 - Dry Run time in seconds) + S (30 if shortest path is completed) + L (5 if LED glows) + T (150 - Actual Run time, only if shortest path is used) - P (penalties).
        
    - **Match**

        + Now there will be two rounds per match, one to scout and find the shortest path. the next one to go as fast as possible through the shortest path.

        + Memorize
            * Part one cover every path (create some logic so that it does)
                - eg:- on junction note pos
                - on next junction come back to check other possiblities
                    - "Im not sure if this works so think and creat youre own logic to maximize
        + Main Run
            * First after figuring out the fastes route from the route from last run exicute it
            - speed up on straighter sections
            - choose fastest path not shortest path

        * The bot will start before the T junction so it must accelarate when all IRs are on white
        * The bot is supposed to stop when it reaches the end so stop the bot when all IRs are on black
            - but have some logic to preventing it to stop on junction (T or Cross) since even in those positions they might come to a stop

        * After run note time(of both runs), map and score in an othe file

## Physical Recreation ##

* IR sensor ar given to A0 to A6, as in from LSen_Edge - A0, LSen_2 - A1, LSen_1 - A2 ....... RSen_Edge - A6
* 

## Debugging ##

+ Test No:1
    * Friction is a lot more than expected
        - Doesn't turn enough at dead ends (roughly 145, it should be 180 right?)
    * overshots the turns by quite a bit
        - even in the 2nd run (with memory) it doesn't slow down before the turn
    * Slower on the 1st run faster on the 2nd
        - even with the lowered speed it over shoots, lower the speed a bit more (set to 75% wrt current speed)
        - on the main run go with the initial speed (the one before halfing all the speeds)
            - I beleive you have the code to slow it down before turns but rn it doesn't seem to be working
    * On caliberaation note 180 degree
        - on calliberation ill be keeping it on one straight line so that you can detect the first line and then the second time so that you know how much 180 degree is
    * misses paths
        - I beleive during turn it doesnt detect the line
            - since regularly at the dead end it just does a 360 and continue outside the map
            - go slower on the turns during 1st, so it might notice them better
            - and prortionally faster on the 2nd run (main)