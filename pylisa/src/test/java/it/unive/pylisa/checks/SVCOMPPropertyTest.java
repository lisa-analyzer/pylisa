package it.unive.pylisa.checks;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import org.junit.Test;

public class SVCOMPPropertyTest {

	@Test
	public void propertyFilesOfSvBenchmarks() {
		assertEquals(SVCOMPProperty.ASSERTION_SAFETY,
				SVCOMPProperty.of("CHECK( init(main()), ! uncaught(AssertionError))\n"));
		assertEquals(SVCOMPProperty.ARITHMETIC,
				SVCOMPProperty.of("CHECK( init(main()), ! uncaught(ZeroDivisionError))\n"
						+ "CHECK( init(main()), ! uncaught(FloatingPointError))\n\n"));
		assertEquals(SVCOMPProperty.DATA_LOOKUP,
				SVCOMPProperty.of("CHECK( init(main()), ! uncaught(KeyError))\n"
						+ "CHECK( init(main()), ! uncaught(IndexError))\n"));
		assertEquals(SVCOMPProperty.DYNAMIC_TYPING,
				SVCOMPProperty.of("CHECK( init(main()), ! uncaught(TypeError))\n"
						+ "CHECK( init(main()), ! uncaught(AttributeError))\n"));
	}

	@Test
	public void linesInAnyOrderAndBlanks() {
		assertEquals(SVCOMPProperty.DATA_LOOKUP,
				SVCOMPProperty.of("  CHECK(init(main()),!uncaught(IndexError))\r\n\r\nCHECK( init(main()), ! uncaught(KeyError))"));
	}

	@Test
	public void otherPropertiesAreUnknown() {
		// only one of the exceptions of a property
		assertNull(SVCOMPProperty.of("CHECK( init(main()), ! uncaught(KeyError))\n"));
		// the exceptions of two properties
		assertNull(SVCOMPProperty.of("CHECK( init(main()), ! uncaught(AssertionError))\n"
				+ "CHECK( init(main()), ! uncaught(KeyError))\n"));
		// a property of the Java tasks
		assertNull(SVCOMPProperty.of("CHECK( init(Main.main()), LTL(G assert) )\n"));
		assertNull(SVCOMPProperty.of(""));
	}
}
