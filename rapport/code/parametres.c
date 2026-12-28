/* what counts as an object */
#define GAP 0.25f            /* points closer than this belong to the same group, m */
#define MIN_WIDTH 0.10f      /* m */
#define MAX_WIDTH 1.50f      /* m */
#define CLEARANCE 0.45f      /* open space needed around an object, m */
#define DEPTH_STEP 0.30f     /* the background must be this much farther, m */
#define DETECT_RANGE 6.0f    /* m */
#define CONFIRM_TIME 2.0     /* it must stand still this long, s */
#define SAME_OBJECT 1.2f     /* m; do not visit the same object twice */
/* People may stop when the robot comes close, so decide what stands still from farther away. */
#define JUDGE_DISTANCE 1.6f  /* m */

/* driving */
#define MAX_TURN 0.9f        /* rad/s */
#define ARRIVE_DISTANCE 0.65f /* from the LiDAR to the object's surface, m */
#define TARGET_REACH 0.8f     /* the route ends this close to the object, then drive straight, m */
#define GIVE_UP_TIME 20.0     /* without getting closer, s */
#define TARGET_TIME 90.0      /* longest time for one object, s */
#define RETRY_TIME 60.0       /* try an object that was given up again after this, s */
#define STUCK_TIME 2.5        /* neither moving nor turning for this long means stuck, s */
#define SPIN_TIME 8.0         /* and so does turning on the spot for this long, s */
