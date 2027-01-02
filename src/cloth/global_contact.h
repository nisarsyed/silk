#ifndef SILK_GLOBAL_CONTACT_H
#define SILK_GLOBAL_CONTACT_H

#include <stdint.h>

#include "factor.h"
#include "silk/world.h"

/* Collider contact in the global solver, without penalty springs.
 *
 * Contact. Every trial step moves vertices that entered a collider's shell
 * back to its surface, so cloth never rests inside one (a projected
 * quasi-Newton method; Bertsekas 1982). A vertex on the surface that the
 * potential presses into it is in contact: it moves only along the surface,
 * and the gradient along the normal is the load it carries.
 *
 * Friction. A vertex in contact pays mu load |u| for ending the substep u
 * away from where it touched. The kink at u = 0 is static friction: the
 * vertex stays exactly there unless the cloth pulls harder than mu load. It
 * is handled as OWL-QN handles an L1 term (Andrew and Gao 2007).
 *
 * Relaxation. Moving a vertex to the surface by itself stretches the cloth
 * around it, and 1 mm costs so much energy that the line search would cut
 * the whole step. A few vertex block sweeps over the vertices near contact
 * let the cloth follow before the step is judged.
 *
 * None of this enters the matrix, so touching costs no factorization. */

/* Starts a substep: clears its contacts and moves x out of the colliders. */
void sl_contact_begin(sl_world_state *state, uint32_t cloth);

/* Finds the vertices in contact at x and their loads, from the gradient at
 * x. Returns the friction energy there, J. */
double sl_contact_update(sl_world_state *state, uint32_t cloth);

/* Friction energy at x with the current loads, J. */
double sl_contact_friction(const sl_world_state *state, uint32_t cloth);

/* Rewrites the vertices in contact in slope, a copy of the gradient at x:
 * adds friction, and drops what the surface and static friction carry. */
void sl_contact_slope(const sl_world_state *state, uint32_t cloth,
                      sl_lane4 *slope);

/* Removes from a the motion the surface and static friction prevent. */
void sl_contact_restrict(const sl_world_state *state, uint32_t cloth,
                         sl_lane4 *a);

/* Holds the vertices at rest that get less than half as far as the direction
 * takes them: it points against the way they are driven, or into a second
 * collider. The rest of it counts on their moving, and may be no help without.
 * Returns whether there were any. */
bool sl_contact_hold(sl_world_state *state, uint32_t cloth);

/* Makes x, a trial step from x_last, respect contact and friction. With
 * `sweeps` it then also settles the vertices near contact one at a time,
 * which helps most moves but need not lower the energy, and returns whether
 * there were any. Without, x tends to x_last as the step does. */
bool sl_contact_project(sl_world_state *state, uint32_t cloth, bool sweeps);
double sl_contact_fall(const sl_world_state *state, uint32_t cloth);

#endif /* SILK_GLOBAL_CONTACT_H */
