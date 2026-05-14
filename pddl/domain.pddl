(define (domain SEM)
    (:requirements :strips :typing :negative-preconditions)

    (:types
        robot - object
        waypoint - object
    )

    (:predicates
        (robot_at ?bot - robot ?loc - waypoint)
        (visited ?loc - waypoint)
        (connected ?from - waypoint ?to - waypoint)
        (critical_energy_at ?loc - waypoint)
        (high_energy_at ?loc - waypoint)
        (phase_critical)
        (phase_high)
        (phase_normal)
    )

    (:action move
        :parameters (?bot - robot ?from - waypoint ?to - waypoint)
        :precondition (and
            (robot_at ?bot ?from)
            (connected ?from ?to)
        )
        :effect (and
            (not (robot_at ?bot ?from))
            (robot_at ?bot ?to)
        )
    )

    (:action visit_critical
        :parameters (?bot - robot ?loc - waypoint)
        :precondition (and
            (robot_at ?bot ?loc)
            (phase_critical)
            (critical_energy_at ?loc)
        )
        :effect (and
            (visited ?loc)
            (not (phase_critical))
            (not (critical_energy_at ?loc))
            (phase_high)
        )
    )

    (:action visit_high
        :parameters (?bot - robot ?loc - waypoint)
        :precondition (and
            (robot_at ?bot ?loc)
            (phase_high)
            (high_energy_at ?loc)
        )
        :effect (and
            (visited ?loc)
            (not (phase_high))
            (not (high_energy_at ?loc))
            (phase_normal)
        )
    )

    (:action visit_waypoint
        :parameters (?bot - robot ?loc - waypoint)
        :precondition (and
            (robot_at ?bot ?loc)
            (phase_normal)
            (not (visited ?loc))
        )
        :effect (visited ?loc)
    )
)
