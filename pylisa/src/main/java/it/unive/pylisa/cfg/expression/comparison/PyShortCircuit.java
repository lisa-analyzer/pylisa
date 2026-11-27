package it.unive.pylisa.cfg.expression.comparison;

import it.unive.lisa.analysis.AbstractDomain;
import it.unive.lisa.analysis.AbstractLattice;
import it.unive.lisa.analysis.Analysis;
import it.unive.lisa.analysis.AnalysisState;
import it.unive.lisa.analysis.SemanticException;
import it.unive.lisa.analysis.StatementStore;
import it.unive.lisa.interprocedural.InterproceduralAnalysis;
import it.unive.lisa.interprocedural.ScopeId;
import it.unive.lisa.lattices.ExpressionSet;
import it.unive.lisa.lattices.Satisfiability;
import it.unive.lisa.program.cfg.CFG;
import it.unive.lisa.program.cfg.CodeLocation;
import it.unive.lisa.program.cfg.statement.Assignment;
import it.unive.lisa.program.cfg.statement.BinaryExpression;
import it.unive.lisa.program.cfg.statement.Expression;
import it.unive.lisa.program.cfg.statement.NaryExpression;
import it.unive.lisa.program.cfg.statement.Statement;
import it.unive.lisa.program.cfg.statement.call.Call;
import it.unive.lisa.program.cfg.statement.literal.Literal;
import it.unive.lisa.program.type.BoolType;
import it.unive.lisa.symbolic.SymbolicExpression;
import it.unive.lisa.symbolic.value.Constant;
import it.unive.lisa.symbolic.value.Identifier;
import it.unive.lisa.symbolic.value.UnaryExpression;
import it.unive.lisa.symbolic.value.operator.binary.LogicalAnd;
import it.unive.lisa.symbolic.value.operator.binary.LogicalOr;
import it.unive.lisa.type.Type;
import it.unive.pylisa.cfg.PyCFG;
import it.unive.pylisa.cfg.expression.PyNameRef;
import it.unive.pylisa.cfg.expression.PyNot;
import it.unive.pylisa.scoping.NameKind;
import it.unive.pylisa.scoping.PyScope;
import it.unive.pylisa.symbolic.operators.LogicalNot;
import java.util.HashSet;
import java.util.Set;

/**
 * The short-circuit boolean operators {@code left and right} and
 * {@code left or right}. The left operand is evaluated first: if it decides the
 * result (i.e., it is false for {@code and}, true for {@code or}), the result
 * is the left operand itself, and the right one is not evaluated; otherwise,
 * the result is the right operand. As in python, the result is one of the
 * operands, of any type (e.g. {@code 0 or "x"} is {@code "x"}). When both
 * operands are booleans computed without side effects (e.g.
 * {@code 0 <= i and i < n}), the result is their logical conjunction (or
 * disjunction): the assumptions made on it (e.g. by the branches of an
 * {@code if}) then refine the values compared by both operands, that would
 * otherwise be assumed separately on the join of the two paths. This also holds
 * when the right operand has side effects (e.g. {@code i < n and
 * xs[i] == 0}, where the subscript is a call), if the left one only reads local
 * variables of a function, that the right one cannot rebind.
 */
public abstract class PyShortCircuit extends BinaryExpression {

	/**
	 * Builds the operator.
	 *
	 * @param cfg           the cfg where the operator is
	 * @param location      the location of the operator
	 * @param constructName the name of the operator
	 * @param left          the left operand
	 * @param right         the right operand
	 */
	protected PyShortCircuit(
			CFG cfg,
			CodeLocation location,
			String constructName,
			Expression left,
			Expression right) {
		super(cfg, location, constructName, left, right);
	}

	/**
	 * Whether the left operand decides the result when it is true (as for
	 * {@code or}) rather than when it is false (as for {@code and}).
	 *
	 * @return whether a true left operand is the result
	 */
	protected abstract boolean decidedByTrue();

	@Override
	protected int compareSameClassAndParams(
			Statement o) {
		return 0;
	}

	@Override
	public <A extends AbstractLattice<A>, D extends AbstractDomain<A>> AnalysisState<A> forwardSemantics(
			AnalysisState<A> entryState,
			InterproceduralAnalysis<A, D> interprocedural,
			StatementStore<A> expressions)
			throws SemanticException {
		Analysis<A, D> analysis = interprocedural.getAnalysis();
		ScopeId<A> context = interprocedural.getCurrentContext();
		Expression left = getLeft();
		Expression right = getRight();

		AnalysisState<A> postLeft = left.forwardSemantics(entryState, interprocedural, expressions);
		expressions.put(left, postLeft);

		// the errors raised by the left operand are kept
		AnalysisState<A> decided = postLeft.bottomExecution();
		AnalysisState<A> other = postLeft.bottomExecution();
		boolean canDecide = false, canContinue = false;
		for (SymbolicExpression value : postLeft.getExecutionExpressions())
			for (SymbolicExpression cond : analysis.rewrite(postLeft, value, context, this)) {
				Satisfiability sat = analysis.satisfies(postLeft, cond, context, this);
				if (sat == Satisfiability.BOTTOM)
					continue;
				if (sat == Satisfiability.UNKNOWN) {
					// e.g. an object, that is true unless its class defines
					// __bool__ or __len__
					Set<Type> types = analysis.getRuntimeTypesOf(postLeft, cond, context, this);
					if (!types.isEmpty() && types.stream().allMatch(PyNot::alwaysTrue))
						sat = Satisfiability.SATISFIED;
				}
				// not cond, for values of any type (see LogicalNot)
				UnaryExpression negated = new UnaryExpression(BoolType.INSTANCE, cond, LogicalNot.INSTANCE,
						cond.getCodeLocation());
				boolean maybeTrue = sat != Satisfiability.NOT_SATISFIED;
				boolean maybeFalse = sat != Satisfiability.SATISFIED;
				if (decidedByTrue() ? maybeTrue : maybeFalse) {
					// the result is the left operand
					canDecide = true;
					AnalysisState<A> assumed = analysis.assume(postLeft, decidedByTrue() ? cond : negated, context,
							left, this);
					decided = decided.lub(assumed.withExecutionExpression(value));
				}
				if (decidedByTrue() ? maybeFalse : maybeTrue) {
					// the right operand is evaluated
					canContinue = true;
					other = other
							.lub(analysis.assume(postLeft, decidedByTrue() ? negated : cond, context, left, right));
				}
			}

		AnalysisState<A> postRight = null;
		if (canContinue) {
			// the value of the left operand is consumed here
			postRight = right.forwardSemantics(
					other.forgetIdentifiers(left.getMetaVariables(), this), interprocedural, expressions);
			expressions.put(right, postRight);
		}
		boolean completes = postRight != null && !postRight.getExecutionState().isBottom();
		// also when the left operand never decides the result, where the
		// combination is equivalent to the right operand: the expressions of
		// this operator are then the same in all the iterations of a loop
		ExpressionSet combined = completes ? combine(analysis, postLeft, postRight, context) : null;

		AnalysisState<A> result = postLeft.bottomExecution();
		if (canDecide && !decided.getExecutionState().isBottom()) {
			// the value of the left operand is the value of this expression:
			// its meta variables are forgotten by the statement that consumes
			// it
			result = result.lub(combined != null ? decided : yielded(analysis, decided, context));
			getMetaVariables().addAll(left.getMetaVariables());
		}
		if (postRight != null)
			if (!completes)
				// the right operand never completes normally (e.g., it
				// raises): only its errors contribute, and not the
				// expressions left on its stack
				result = result.lub(postRight.withExecution(postRight.getExecution().bottom()));
			else {
				result = result.lub(combined != null ? postRight : yielded(analysis, postRight, context));
				getMetaVariables().addAll(right.getMetaVariables());
			}
		if (combined != null)
			result = result.withExecutionExpressions(combined);
		return result;
	}

	// the given state of the executions where this operator yields the values
	// computed by one of its operands, as computed by this operator: the
	// executions where it yields the other operand are not mistaken for the
	// ones yielding these values (e.g., the value of the left operand, that it
	// computed in both); not used when the result is the combination of the
	// operands, that this operator computes in all the executions
	private <A extends AbstractLattice<A>, D extends AbstractDomain<A>> AnalysisState<A> yielded(
			Analysis<A, D> analysis,
			AnalysisState<A> state,
			ScopeId<A> context)
			throws SemanticException {
		AnalysisState<A> yielded = state.bottomExecution();
		for (SymbolicExpression value : state.getExecutionExpressions())
			yielded = yielded.lub(analysis.smallStepSemantics(state, value, context, this));
		return yielded;
	}

	// the conjunction (or disjunction) of the values of the operands, if they
	// are booleans computed without side effects, that can be evaluated
	// after the right operand: the operands contain no calls nor
	// assignments, and their values only read the names they contain (a call
	// performed by an operator, e.g. a __lt__ of the program, leaves its
	// result in a variable that is not one of them)
	private <A extends AbstractLattice<A>, D extends AbstractDomain<A>> ExpressionSet combine(
			Analysis<A, D> analysis,
			AnalysisState<A> postLeft,
			AnalysisState<A> postRight,
			ScopeId<A> context)
			throws SemanticException {
		Set<Identifier> names = new HashSet<>();
		if (!pure(getLeft(), names) || !booleans(analysis, postLeft, names, context))
			return null;
		if (!(pure(getRight(), names) && booleans(analysis, postRight, names, context))
				&& (!locals(getLeft()) || assigns(getRight()) || !booleans(analysis, postRight, null, context)))
			// the values of the left operand might not hold after the side
			// effects of the right one (e.g. a call, or the reads of the heap)
			return null;
		Set<SymbolicExpression> combined = new HashSet<>();
		for (SymbolicExpression l : postLeft.getExecutionExpressions())
			for (SymbolicExpression r : postRight.getExecutionExpressions())
				combined.add(new it.unive.lisa.symbolic.value.BinaryExpression(BoolType.INSTANCE, l, r,
						decidedByTrue() ? LogicalOr.INSTANCE : LogicalAnd.INSTANCE, getLocation()));
		return new ExpressionSet(combined);
	}

	// whether the expression contains no calls nor assignments, collecting the
	// identifiers of the names it contains
	private static boolean pure(
			Expression expression,
			Set<Identifier> names) {
		if (expression instanceof Call || expression instanceof Assignment)
			return false;
		if (expression instanceof PyNameRef) {
			names.add(((PyNameRef) expression).getIdentifier());
			return true;
		}
		if (expression instanceof NaryExpression) {
			for (Expression sub : ((NaryExpression) expression).getSubExpressions())
				if (!pure(sub, names))
					return false;
			return true;
		}
		return expression instanceof Literal;
	}

	// whether the names contained in the expression are local variables of a
	// function (not shared with nested functions): the calls cannot rebind
	// them
	private boolean locals(
			Expression expression) {
		if (!(getCFG() instanceof PyCFG)
				|| ((PyCFG) getCFG()).getScope().getKind() != PyScope.ScopeKind.FUNCTION)
			return false;
		if (expression instanceof PyNameRef)
			return ((PyNameRef) expression).getKind() == NameKind.LOCAL;
		if (expression instanceof NaryExpression) {
			for (Expression sub : ((NaryExpression) expression).getSubExpressions())
				if (!locals(sub))
					return false;
		}
		return true;
	}

	// whether the expression contains an assignment (e.g. i := i + 1)
	private static boolean assigns(
			Expression expression) {
		if (expression instanceof Assignment)
			return true;
		if (expression instanceof NaryExpression)
			for (Expression sub : ((NaryExpression) expression).getSubExpressions())
				if (assigns(sub))
					return true;
		return false;
	}

	// whether the values computed in the state are booleans that only read the
	// given names (any name, if names is null)
	private <A extends AbstractLattice<A>, D extends AbstractDomain<A>> boolean booleans(
			Analysis<A, D> analysis,
			AnalysisState<A> state,
			Set<Identifier> names,
			ScopeId<A> context)
			throws SemanticException {
		for (SymbolicExpression value : state.getExecutionExpressions()) {
			if (names != null && !reads(value, names))
				return false;
			Set<Type> types = analysis.getRuntimeTypesOf(state, value, context, this);
			if (types.isEmpty() || !types.stream().allMatch(Type::isBooleanType))
				return false;
		}
		return true;
	}

	// whether the symbolic expression is built from constants and the given
	// identifiers only
	private static boolean reads(
			SymbolicExpression expression,
			Set<Identifier> names) {
		if (expression instanceof Constant)
			return true;
		if (expression instanceof Identifier)
			return names.contains(expression);
		if (expression instanceof UnaryExpression)
			return reads(((UnaryExpression) expression).getExpression(), names);
		if (expression instanceof it.unive.lisa.symbolic.value.BinaryExpression) {
			it.unive.lisa.symbolic.value.BinaryExpression binary = (it.unive.lisa.symbolic.value.BinaryExpression) expression;
			return reads(binary.getLeft(), names) && reads(binary.getRight(), names);
		}
		return false;
	}

	@Override
	public <A extends AbstractLattice<A>, D extends AbstractDomain<A>> AnalysisState<A> fwdBinarySemantics(
			InterproceduralAnalysis<A, D> interprocedural,
			AnalysisState<A> state,
			SymbolicExpression left,
			SymbolicExpression right,
			StatementStore<A> expressions)
			throws SemanticException {
		// never invoked: forwardSemantics evaluates the operands
		throw new SemanticException("Boolean operators are evaluated by forwardSemantics");
	}

	@Override
	public <A extends AbstractLattice<A>, D extends AbstractDomain<A>> AnalysisState<A> forwardSemanticsAux(
			InterproceduralAnalysis<A, D> interprocedural,
			AnalysisState<A> state,
			ExpressionSet[] params,
			StatementStore<A> expressions)
			throws SemanticException {
		// never invoked: forwardSemantics evaluates the operands
		throw new SemanticException("Boolean operators are evaluated by forwardSemantics");
	}
}
