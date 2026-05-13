(define (domain SEM)
    (:requirements :strips :typing)

    (:types
        robot - object
        waypoint -object    
    )

    (:predicates
        (robot_at ?bot - robot ?loc - waypoint)
        (visited ?loc - waypoint)
        (connected ?from  - waypoint ?to - waypoint)

        (critical_energy_active)
        (critical_energy_at ?loc - waypoint)

        (high_energy_active)
        (high_energy_at ?loc - waypoint)

        (occupied ?loc - waypoint)
        (light_stat ?loc - waypoint)
    )

    (:action visit_critical
        :parameters (?bot - robot ?from - waypoint ?to - waypoint)
        :precondition (and
            (robot_at ?bot ?from)
            (connected ?from ?to)
            (critical_energy_active)
            (critical_energy_at ?to)
        )
        :effect (and
            (not (robot_at ?bot ?from))
            (robot_at ?bot ?to)
            (visited ?to)
            (not (critical_energy_active))
            (not (critical_energy_at ?to))
            )    
        )
    
    (:action visit_high
        :parameters (?bot - robot ?from - waypoint ?to - waypoint)
        :precondition (and
            (robot_at ?bot ?from)
            (connected ?from ?to)
            (not (critical_energy_active))
            (high_energy_active)
            (high_energy_at ?to)
        )
        :effect (and
            (not (robot_at ?bot ?from))
            (robot_at ?bot ?to)
            (visited ?to)
            (not (high_energy_active))
            (not (high_energy_at ?to))
            )    
        )    

    (:action visit_waypoint
        :parameters (?bot - robot ?from -waypoint ?to - waypoint)
        :precondition (and
            (robot_at ?bot ?from)
            (connected ?from ?to)
            (not (critical_energy_active))
            (not (high_energy_active))
            (not (visited ?to))
            )
        :effect (and
            (not (robot_at ?bot ?from))
            (robot_at ?bot ?to)
            (visited ?to)
            )
        )
)