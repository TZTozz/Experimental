(define (problem treasure_hunt_1)

    (:domain treasure_hunt)

    (:objects 
        rosbot - robot
        start a b c d - location

    )

    (:init 
        (robot_at rosbot start)
        (robot_free rosbot)    
        (target a)
    )

    ( :goal
        (treasure_found)
    )
)
